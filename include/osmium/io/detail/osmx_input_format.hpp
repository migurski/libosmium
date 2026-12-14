#ifndef OSMIUM_IO_DETAIL_OSMX_INPUT_FORMAT_HPP
#define OSMIUM_IO_DETAIL_OSMX_INPUT_FORMAT_HPP

/*

Parser for OSMExpress (.osmx) files.

An .osmx file is an LMDB database containing Cap'n Proto serialized
OSM data. This parser reads the LMDB sub-databases directly (bypassing
the normal input queue / decompressor pipeline) and builds osmium
memory buffers.

LMDB sub-databases used:
  - "locations" : node_id (uint64) -> lon_i32, lat_i32, version_i32 (12 bytes)
  - "nodes"     : node_id (uint64) -> capnp Node (tagged nodes only)
  - "ways"      : way_id  (uint64) -> capnp Way
  - "relations" : rel_id  (uint64) -> capnp Relation

Uses compiled Cap'n Proto schema (osmx.capnp) for type-safe
deserialization via generated C++ bindings.

*/

#include <osmium/builder/osm_object_builder.hpp>
#include <osmium/io/detail/input_format.hpp>
#include <osmium/io/file_format.hpp>
#include <osmium/io/header.hpp>
#include <osmium/memory/buffer.hpp>
#include <osmium/osm/entity_bits.hpp>
#include <osmium/osm/location.hpp>
#include <osmium/osm/timestamp.hpp>
#include <osmium/osm/types.hpp>
#include <osmium/thread/util.hpp>

#include <capnp/message.h>
#include <capnp/serialize.h>
#include <kj/array.h>

// Generated from osmx.capnp by capnpc -oc++ (lives in /src/src/)
#include "osmx.capnp.h"

#include <lmdb.h>

#include <cstdint>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>

namespace osmium {

    namespace io {

        namespace detail {

            // RAII wrapper for an LMDB environment + read transaction.
            class LmdbReader {

                MDB_env* m_env = nullptr;
                MDB_txn* m_txn = nullptr;

                void check(int rc, const char* context) {
                    if (rc != 0) {
                        throw std::runtime_error{
                            std::string{"LMDB error in "} + context +
                            ": " + mdb_strerror(rc)};
                    }
                }

            public:

                explicit LmdbReader(const std::string& path) {
                    check(mdb_env_create(&m_env), "mdb_env_create");
                    check(mdb_env_set_maxdbs(m_env, 12), "mdb_env_set_maxdbs");
                    // Set map size large enough for any .osmx file.
                    // For read-only, this just sets the mmap window.
                    check(mdb_env_set_mapsize(m_env, 4ULL * 1024 * 1024 * 1024),
                          "mdb_env_set_mapsize");
                    // Open read-only, no locking (single reader)
                    check(mdb_env_open(m_env, path.c_str(),
                                       MDB_RDONLY | MDB_NOSUBDIR | MDB_NOLOCK,
                                       0644),
                          "mdb_env_open");
                    check(mdb_txn_begin(m_env, nullptr, MDB_RDONLY, &m_txn),
                          "mdb_txn_begin");
                }

                ~LmdbReader() noexcept {
                    if (m_txn) mdb_txn_abort(m_txn);
                    if (m_env) mdb_env_close(m_env);
                }

                LmdbReader(const LmdbReader&) = delete;
                LmdbReader& operator=(const LmdbReader&) = delete;

                MDB_txn* txn() const noexcept { return m_txn; }

                MDB_dbi open_db(const char* name, unsigned int flags = 0) {
                    MDB_dbi dbi;
                    check(mdb_dbi_open(m_txn, name, flags, &dbi), name);
                    return dbi;
                }

            }; // class LmdbReader

            // RAII wrapper for an LMDB cursor.
            class LmdbCursor {

                MDB_cursor* m_cursor = nullptr;

            public:

                LmdbCursor(MDB_txn* txn, MDB_dbi dbi) {
                    int rc = mdb_cursor_open(txn, dbi, &m_cursor);
                    if (rc != 0) {
                        throw std::runtime_error{
                            std::string{"mdb_cursor_open: "} +
                            mdb_strerror(rc)};
                    }
                }

                ~LmdbCursor() noexcept {
                    if (m_cursor) mdb_cursor_close(m_cursor);
                }

                LmdbCursor(const LmdbCursor&) = delete;
                LmdbCursor& operator=(const LmdbCursor&) = delete;

                // Returns false at end of database.
                bool get(MDB_val* key, MDB_val* data, MDB_cursor_op op) {
                    int rc = mdb_cursor_get(m_cursor, key, data, op);
                    if (rc == MDB_NOTFOUND) return false;
                    if (rc != 0) {
                        throw std::runtime_error{
                            std::string{"mdb_cursor_get: "} +
                            mdb_strerror(rc)};
                    }
                    return true;
                }

            }; // class LmdbCursor

            // Read a capnp message from an LMDB value.
            // LMDB values store raw capnp serialized bytes (with segment table).
            inline capnp::FlatArrayMessageReader make_capnp_reader(
                    const MDB_val& val) {
                auto words = kj::arrayPtr(
                    reinterpret_cast<const capnp::word*>(val.mv_data),
                    val.mv_size / sizeof(capnp::word));
                return capnp::FlatArrayMessageReader{words};
            }

            // Read metadata from a capnp message and set it on the
            // osmium object. Sets version, timestamp, changeset, uid.
            template <typename Reader>
            inline void set_metadata_from_capnp(
                    osmium::OSMObject& object,
                    Reader reader) {
                if (!reader.hasMetadata()) return;
                auto meta = reader.getMetadata();
                object.set_version(
                    static_cast<osmium::object_version_type>(
                        meta.getVersion()));
                object.set_timestamp(osmium::Timestamp{
                    static_cast<uint32_t>(meta.getTimestamp())});
                object.set_changeset(
                    static_cast<osmium::changeset_id_type>(
                        meta.getChangeset()));
                object.set_uid(
                    static_cast<osmium::user_id_type>(
                        meta.getUid()));
            }

            // Read a capnp Text list (alternating key, value strings)
            // and add them as tags to the builder.
            template <typename Reader>
            inline void add_tags_from_capnp(
                    osmium::builder::Builder& parent_builder,
                    Reader reader) {
                if (!reader.hasTags()) return;
                auto tags = reader.getTags();
                auto size = tags.size();
                if (size < 2) return;

                osmium::builder::TagListBuilder tag_builder{parent_builder};
                for (unsigned int i = 0; i + 1 < size; i += 2) {
                    tag_builder.add_tag(
                        tags[i].cStr(), tags[i + 1].cStr());
                }
            }

            class OSMXParser final : public Parser {

                enum {
                    initial_buffer_size = 1024UL * 1024UL
                };

                std::string m_filename;

                osmium::memory::Buffer new_buffer() {
                    return osmium::memory::Buffer{
                        initial_buffer_size,
                        osmium::memory::Buffer::auto_grow::internal};
                }

                void flush_buffer(osmium::memory::Buffer& buffer) {
                    if (buffer.committed() > 0) {
                        send_to_output_queue(std::move(buffer));
                        buffer = new_buffer();
                    }
                }

                void maybe_flush(osmium::memory::Buffer& buffer) {
                    if (buffer.committed() > initial_buffer_size / 2) {
                        flush_buffer(buffer);
                    }
                }

                // --- Node reading ---
                // All nodes are in "locations" (lon, lat, version).
                // Tagged nodes also appear in "nodes" (capnp with tags).
                void read_nodes(LmdbReader& lmdb,
                                osmium::memory::Buffer& buffer) {
                    if (!(read_types() & osmium::osm_entity_bits::node)) {
                        return;
                    }

                    MDB_dbi locations_dbi = lmdb.open_db(
                        "locations", MDB_INTEGERKEY);
                    MDB_dbi nodes_dbi = lmdb.open_db(
                        "nodes", MDB_INTEGERKEY);

                    LmdbCursor loc_cursor{lmdb.txn(), locations_dbi};
                    MDB_val key, data;

                    while (loc_cursor.get(&key, &data, MDB_NEXT)) {
                        uint64_t node_id;
                        std::memcpy(&node_id, key.mv_data, sizeof(node_id));

                        // Location value: 12 bytes = lon_i32, lat_i32, version_i32
                        const auto* loc_data =
                            static_cast<const int32_t*>(data.mv_data);
                        int32_t lon_i = loc_data[0];
                        int32_t lat_i = loc_data[1];
                        int32_t version = loc_data[2];

                        // Check if this node has tags (exists in "nodes" db)
                        MDB_val node_key;
                        node_key.mv_size = sizeof(node_id);
                        node_key.mv_data = &node_id;
                        MDB_val node_data;
                        int rc = mdb_get(lmdb.txn(), nodes_dbi,
                                         &node_key, &node_data);

                        {
                            osmium::builder::NodeBuilder node_builder{buffer};
                            osmium::Node& node = node_builder.object();
                            node.set_id(static_cast<osmium::object_id_type>(
                                node_id));
                            node.set_version(
                                static_cast<osmium::object_version_type>(
                                    version));
                            // .osmx stores coords as int32 / 1e7
                            // osmium Location stores coords as int32 / 1e7
                            // — same encoding, direct assignment
                            node.set_location(osmium::Location{lon_i, lat_i});

                            if (rc == 0) {
                                // Tagged node — read capnp message for tags + metadata
                                auto reader = make_capnp_reader(node_data);
                                auto node_msg = reader.getRoot<::Node>();
                                set_metadata_from_capnp(node, node_msg);
                                add_tags_from_capnp(
                                    node_builder, node_msg);
                            }
                        }
                        buffer.commit();
                        maybe_flush(buffer);
                    }
                }

                // --- Way reading ---
                void read_ways(LmdbReader& lmdb,
                               osmium::memory::Buffer& buffer) {
                    if (!(read_types() & osmium::osm_entity_bits::way)) {
                        return;
                    }

                    MDB_dbi ways_dbi = lmdb.open_db("ways", MDB_INTEGERKEY);
                    LmdbCursor cursor{lmdb.txn(), ways_dbi};
                    MDB_val key, data;

                    while (cursor.get(&key, &data, MDB_NEXT)) {
                        uint64_t way_id;
                        std::memcpy(&way_id, key.mv_data, sizeof(way_id));

                        auto reader = make_capnp_reader(data);
                        auto way = reader.getRoot<::Way>();

                        {
                            osmium::builder::WayBuilder way_builder{buffer};
                            osmium::Way& way_obj = way_builder.object();
                            way_obj.set_id(
                                static_cast<osmium::object_id_type>(way_id));
                            set_metadata_from_capnp(way_obj, way);

                            // Way node references
                            if (way.hasNodes()) {
                                auto nodes = way.getNodes();
                                osmium::builder::WayNodeListBuilder wnl{
                                    way_builder};
                                for (auto ref : nodes) {
                                    wnl.add_node_ref(
                                        static_cast<osmium::object_id_type>(
                                            ref));
                                }
                            }

                            // Way tags
                            add_tags_from_capnp(way_builder, way);
                        }
                        buffer.commit();
                        maybe_flush(buffer);
                    }
                }

                // --- Relation reading ---
                void read_relations(LmdbReader& lmdb,
                                    osmium::memory::Buffer& buffer) {
                    if (!(read_types() &
                          osmium::osm_entity_bits::relation)) {
                        return;
                    }

                    MDB_dbi rels_dbi = lmdb.open_db(
                        "relations", MDB_INTEGERKEY);
                    LmdbCursor cursor{lmdb.txn(), rels_dbi};
                    MDB_val key, data;

                    while (cursor.get(&key, &data, MDB_NEXT)) {
                        uint64_t rel_id;
                        std::memcpy(&rel_id, key.mv_data, sizeof(rel_id));

                        auto reader = make_capnp_reader(data);
                        auto rel = reader.getRoot<::Relation>();

                        {
                            osmium::builder::RelationBuilder rel_builder{
                                buffer};
                            osmium::Relation& rel_obj =
                                rel_builder.object();
                            rel_obj.set_id(
                                static_cast<osmium::object_id_type>(rel_id));
                            set_metadata_from_capnp(rel_obj, rel);

                            // Relation members
                            if (rel.hasMembers()) {
                                auto members = rel.getMembers();
                                osmium::builder::RelationMemberListBuilder
                                    rml{rel_builder};
                                for (auto member : members) {
                                    auto ref = member.getRef();
                                    auto type_val = member.getType();

                                    osmium::item_type member_type;
                                    switch (type_val) {
                                        case ::RelationMember::Type::NODE:
                                            member_type =
                                                osmium::item_type::node;
                                            break;
                                        case ::RelationMember::Type::WAY:
                                            member_type =
                                                osmium::item_type::way;
                                            break;
                                        case ::RelationMember::Type::RELATION:
                                            member_type =
                                                osmium::item_type::relation;
                                            break;
                                        default:
                                            member_type =
                                                osmium::item_type::node;
                                    }

                                    rml.add_member(
                                        member_type,
                                        static_cast<osmium::object_id_type>(
                                            ref),
                                        member.getRole().cStr());
                                }
                            }

                            // Relation tags
                            add_tags_from_capnp(rel_builder, rel);
                        }
                        buffer.commit();
                        maybe_flush(buffer);
                    }
                }

            public:

                explicit OSMXParser(parser_arguments& args) :
                    Parser(args),
                    m_filename(std::move(args.filename)) {
                }

                OSMXParser(const OSMXParser&) = delete;
                OSMXParser& operator=(const OSMXParser&) = delete;
                OSMXParser(OSMXParser&&) = delete;
                OSMXParser& operator=(OSMXParser&&) = delete;

                ~OSMXParser() noexcept override = default;

                void run() override {
                    osmium::thread::set_thread_name("_osmium_osmx_in");

                    // Drain the input queue — the read thread will have
                    // started feeding decompressed bytes, but we don't
                    // need them (we read LMDB directly).
                    while (!input_done()) {
                        get_input();
                    }

                    // Set a minimal header
                    osmium::io::Header header;
                    header.set("generator", "osmx");
                    set_header_value(header);

                    if (read_types() == osmium::osm_entity_bits::nothing) {
                        return;
                    }

                    LmdbReader lmdb{m_filename};
                    osmium::memory::Buffer buffer = new_buffer();

                    read_nodes(lmdb, buffer);
                    read_ways(lmdb, buffer);
                    read_relations(lmdb, buffer);

                    flush_buffer(buffer);
                }

            }; // class OSMXParser

            // Register the osmx parser with the ParserFactory
            const bool registered_osmx_parser =
                ParserFactory::instance().register_parser(
                    file_format::osmx,
                    [](parser_arguments& args) {
                        return std::unique_ptr<Parser>(
                            new OSMXParser{args});
                    });

            inline bool get_registered_osmx_parser() noexcept {
                return registered_osmx_parser;
            }

        } // namespace detail

    } // namespace io

} // namespace osmium

#endif // OSMIUM_IO_DETAIL_OSMX_INPUT_FORMAT_HPP
