#pragma once

// flukt::Error on its own, for the units (units.hpp), which need nothing else of Flukt.
// error.hpp has the rest of Flukt's errors.

#include <stdexcept>

namespace flukt {

/// Base class of all exceptions thrown by Flukt.
class Error : public std::runtime_error {
public:
    using std::runtime_error::runtime_error;
};

} // namespace flukt
