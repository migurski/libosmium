#ifndef OSMIUM_IO_OSMX_INPUT_HPP
#define OSMIUM_IO_OSMX_INPUT_HPP

/*

Include this header to enable reading OSMExpress (.osmx) files.
Requires liblmdb and libcapnp to be available.

Usage: just include this header before creating an osmium::io::Reader
for a .osmx file. The parser registers itself with the ParserFactory
at static initialization time.

*/

#include <osmium/io/detail/osmx_input_format.hpp>

#include <osmium/io/reader.hpp>

#endif // OSMIUM_IO_OSMX_INPUT_HPP
