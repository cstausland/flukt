#pragma once

// Files that the command-line program carries with it, so that every copy shows the
// documentation and the examples of its own version. They are generated into the build folder
// by cmake/EmbedFiles.cmake.

#include <span>
#include <string_view>

namespace flukt_cli {

struct EmbeddedFile {
    std::string_view path;    ///< Relative to its folder, with '/', such as "data/motor.csv".
    std::string_view content; ///< The file's text, with LF line ends.
};

/// The pages of docs/ (not the reference, which the program generates), by file name.
std::span<const EmbeddedFile> embedded_docs();

/// The files of examples/, by their paths in that folder.
std::span<const EmbeddedFile> embedded_examples();

} // namespace flukt_cli
