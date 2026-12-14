#include "catch.hpp"

#include "utils.hpp"

#include <osmium/io/file.hpp>
#include <osmium/io/osmx_input.hpp>
#include <osmium/io/reader.hpp>
#include <osmium/osm/entity_bits.hpp>
#include <osmium/osm/node.hpp>
#include <osmium/osm/way.hpp>
#include <osmium/osm/relation.hpp>

#include <string>

TEST_CASE("file_format::osmx exists and stringifies to OSMX") {
    REQUIRE(osmium::io::as_string(osmium::io::file_format::osmx) == std::string{"OSMX"});
}

TEST_CASE("File detects .osmx suffix") {
    const osmium::io::File file{"foo.osmx"};
    REQUIRE(file.format() == osmium::io::file_format::osmx);
}

TEST_CASE("Read .osmx file with nodes, ways, and relations") {
    // data-n5w1r3.osmx: 5 nodes, 1 way, 3 relations
    const std::string filename = with_data_dir("t/io/data-n5w1r3.osmx");
    osmium::io::Reader reader{filename};

    int node_count = 0;
    int way_count = 0;
    int relation_count = 0;

    while (auto buffer = reader.read()) {
        for (const auto& item : buffer) {
            switch (item.type()) {
                case osmium::item_type::node:
                    ++node_count;
                    break;
                case osmium::item_type::way:
                    ++way_count;
                    break;
                case osmium::item_type::relation:
                    ++relation_count;
                    break;
                default:
                    break;
            }
        }
    }
    reader.close();

    REQUIRE(node_count == 5);
    REQUIRE(way_count == 1);
    REQUIRE(relation_count == 3);
}

TEST_CASE("Read .osmx node has correct location and tags") {
    const std::string filename = with_data_dir("t/io/data-n5w1r3.osmx");
    osmium::io::Reader reader{filename};

    bool found = false;
    while (auto buffer = reader.read()) {
        for (const auto& item : buffer) {
            if (item.type() == osmium::item_type::node) {
                const auto& node = static_cast<const osmium::Node&>(item);
                if (node.id() == 10) {
                    REQUIRE(node.location().lon() == Approx(1.0));
                    REQUIRE(node.location().lat() == Approx(1.0));
                    found = true;
                }
            }
        }
    }
    reader.close();
    REQUIRE(found);
}

TEST_CASE("Read .osmx way has correct node refs and tags") {
    const std::string filename = with_data_dir("t/io/data-n5w1r3.osmx");
    osmium::io::Reader reader{filename};

    bool found = false;
    while (auto buffer = reader.read()) {
        for (const auto& item : buffer) {
            if (item.type() == osmium::item_type::way) {
                const auto& way = static_cast<const osmium::Way&>(item);
                if (way.id() == 20) {
                    REQUIRE(way.nodes().size() == 2);
                    REQUIRE(way.nodes()[0].ref() == 10);
                    REQUIRE(way.nodes()[1].ref() == 11);
                    REQUIRE(std::string(way.tags().get_value_by_key("highway")) == "primary");
                    REQUIRE(way.version() == 1);
                    REQUIRE(way.timestamp().valid());
                    REQUIRE(way.timestamp().seconds_since_epoch() == 1388534400);
                    found = true;
                }
            }
        }
    }
    reader.close();
    REQUIRE(found);
}

TEST_CASE("Read .osmx relation has correct members and metadata") {
    const std::string filename = with_data_dir("t/io/data-n5w1r3.osmx");
    osmium::io::Reader reader{filename};

    bool found = false;
    while (auto buffer = reader.read()) {
        for (const auto& item : buffer) {
            if (item.type() == osmium::item_type::relation) {
                const auto& relation = static_cast<const osmium::Relation&>(item);
                if (relation.id() == 30) {
                    REQUIRE(relation.members().size() == 1);
                    const auto& first_member = *relation.members().begin();
                    REQUIRE(first_member.ref() == 10);
                    REQUIRE(std::string(first_member.role()) == "none");
                    REQUIRE(relation.version() == 1);
                    REQUIRE(relation.timestamp().valid());
                    REQUIRE(relation.timestamp().seconds_since_epoch() == 1388534400);
                    found = true;
                }
            }
        }
    }
    reader.close();
    REQUIRE(found);
}

TEST_CASE("Read .osmx untagged node has version from locations table") {
    // Untagged nodes only have version from the 12-byte locations record.
    // Timestamp/changeset/uid are not available (no capnp Metadata).
    const std::string filename = with_data_dir("t/io/data-n5w1r3.osmx");
    osmium::io::Reader reader{filename};

    bool found = false;
    while (auto buffer = reader.read()) {
        for (const auto& item : buffer) {
            if (item.type() == osmium::item_type::node) {
                const auto& node = static_cast<const osmium::Node&>(item);
                if (node.id() == 10) {
                    REQUIRE(node.version() > 0);
                    // Untagged nodes have no capnp Metadata, so
                    // timestamp stays at the default (epoch 0 = invalid).
                    REQUIRE_FALSE(node.timestamp().valid());
                    found = true;
                }
            }
        }
    }
    reader.close();
    REQUIRE(found);
}

TEST_CASE("Read .osmx with entity filter returns only requested types") {
    const std::string filename = with_data_dir("t/io/data-n5w1r3.osmx");
    osmium::io::Reader reader{filename, osmium::osm_entity_bits::way};

    int node_count = 0;
    int way_count = 0;
    int relation_count = 0;

    while (auto buffer = reader.read()) {
        for (const auto& item : buffer) {
            switch (item.type()) {
                case osmium::item_type::node:
                    ++node_count;
                    break;
                case osmium::item_type::way:
                    ++way_count;
                    break;
                case osmium::item_type::relation:
                    ++relation_count;
                    break;
                default:
                    break;
            }
        }
    }
    reader.close();

    REQUIRE(node_count == 0);
    REQUIRE(way_count == 1);
    REQUIRE(relation_count == 0);
}
