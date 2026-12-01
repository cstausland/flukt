#include <flukt/core/error.hpp>
#include <flukt/io/output.hpp>
#include <flukt/io/tables.hpp>
#include <flukt/sim/simulation.hpp>
#include <flukt/version.hpp>

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <set>

namespace flukt {

namespace {

std::string lower(std::string_view s) {
    std::string out(s);
    for (char& c : out) {
        if (c >= 'A' && c <= 'Z') {
            c = static_cast<char>(c - 'A' + 'a');
        }
    }
    return out;
}

json software() {
    return {{"name", "Flukt"},
            {"version", std::string(version())},
            {"revision", std::string(git_revision())}};
}

/// The provenance without the software, which the results give once, by itself.
json provenance_of(const ResultTable& table) {
    json out = table.provenance;
    if (out.is_object()) {
        out.erase("software");
    }
    return out;
}

/// The units by column name, in the columns' order (as JSON text, since nlohmann::json would
/// sort the names).
json units_object(const ResultTable& table) {
    json out = json::object();
    for (const ResultColumn& c : table.columns) {
        out[c.name] = c.unit;
    }
    return out;
}

void append_json_string(std::string& out, std::string_view s) {
    out += json(std::string(s)).dump(-1, ' ', false, json::error_handler_t::replace);
}

void append_json_value(std::string& out, double v) {
    if (v == 0.0 && std::signbit(v)) {
        out += "-0.0"; // "-0" would be read as the integer 0
    } else if (std::isfinite(v)) {
        append_number(out, v);
    } else {
        out += "null";
    }
}

/// JSON text indented by `indent` more spaces after its first line.
std::string indented(const json& value, int indent) {
    const std::string text = value.dump(2, ' ', false, json::error_handler_t::replace);
    std::string out;
    for (char c : text) {
        out += c;
        if (c == '\n') {
            out.append(static_cast<std::size_t>(indent), ' ');
        }
    }
    return out;
}

/// A CSV field: quoted when it holds a comma, a quote or a line break.
std::string csv_field(const std::string& s) {
    if (s.find_first_of(",\"\r\n") == std::string::npos) {
        return s;
    }
    std::string out = "\"";
    for (char c : s) {
        out += c;
        if (c == '"') {
            out += '"';
        }
    }
    return out + "\"";
}

/// A line for a comment: line breaks become spaces.
std::string one_line(std::string s) {
    std::replace(s.begin(), s.end(), '\n', ' ');
    std::replace(s.begin(), s.end(), '\r', ' ');
    return s;
}

// ---------------------------------------------------------------------------------------------
// JSON

std::string encode_json(const ResultTable& table, std::size_t rows) {
    std::string out = "{\n  \"format_version\": 1,\n  \"name\": ";
    append_json_string(out, table.name);
    out += ",\n";
    if (!table.notes.empty()) {
        out += "  \"notes\": " + indented(table.notes, 2) + ",\n";
    }
    out += "  \"software\": " + indented(software(), 2) + ",\n";
    if (!table.provenance.is_null()) {
        out += "  \"provenance\": " + indented(provenance_of(table), 2) + ",\n";
    }
    out += "  \"columns\": [";
    for (std::size_t c = 0; c < table.columns.size(); ++c) {
        out += c == 0 ? "" : ", ";
        append_json_string(out, table.columns[c].name);
    }
    out += "],\n  \"units\": {";
    for (std::size_t c = 0; c < table.columns.size(); ++c) {
        out += c == 0 ? "\n    " : ",\n    ";
        append_json_string(out, table.columns[c].name);
        out += ": ";
        append_json_string(out, table.columns[c].unit);
    }
    out += table.columns.empty() ? "},\n" : "\n  },\n";
    out += "  \"data\": {";
    for (std::size_t c = 0; c < table.columns.size(); ++c) {
        const ResultColumn& column = table.columns[c];
        out += c == 0 ? "\n    " : ",\n    ";
        append_json_string(out, column.name);
        out += ": [";
        for (std::size_t r = 0; r < rows; ++r) {
            if (r > 0) {
                out += ", ";
            }
            if (column.kind == ResultColumn::Kind::text) {
                append_json_string(out, column.texts[r]);
            } else {
                append_json_value(out, column.numbers[r]);
            }
        }
        out += ']';
    }
    out += table.columns.empty() ? "}\n}\n" : "\n  }\n}\n";
    return out;
}

ResultTable decode_json(std::string_view text, const std::string& source) {
    json j;
    try {
        j = json::parse(text);
    } catch (const json::exception& e) {
        throw Error(source + " is not valid JSON: " + e.what());
    }
    if (!j.is_object() || !j.contains("data") || !j.at("data").is_object()) {
        throw Error(source + " is not a table of results: it has no \"data\" object");
    }
    ResultTable t;
    t.name = j.value("name", std::string());
    if (j.contains("notes") && j.at("notes").is_array()) {
        for (const json& n : j.at("notes")) {
            if (n.is_string()) {
                t.notes.push_back(n.get<std::string>());
            }
        }
    }
    if (j.contains("provenance")) {
        t.provenance = j.at("provenance");
    }
    const json& data = j.at("data");
    std::vector<std::string> names;
    if (j.contains("columns") && j.at("columns").is_array()) {
        for (const json& n : j.at("columns")) {
            if (!n.is_string() || !data.contains(n.get<std::string>())) {
                throw Error(source + ": the column " + n.dump() + " has no data");
            }
            names.push_back(n.get<std::string>());
        }
    } else {
        for (const auto& item : data.items()) {
            names.push_back(item.key());
        }
    }
    const json units = j.value("units", json::object());
    for (const std::string& name : names) {
        const json& values = data.at(name);
        if (!values.is_array()) {
            throw Error(source + ": the data of the column '" + name + "' is not a list");
        }
        ResultColumn c;
        c.name = name;
        if (units.is_object() && units.contains(name) && units.at(name).is_string()) {
            c.unit = units.at(name).get<std::string>();
        }
        const bool texts = std::any_of(values.begin(), values.end(),
                                      [](const json& x) { return x.is_string(); });
        c.kind = texts ? ResultColumn::Kind::text : ResultColumn::Kind::number;
        for (const json& v : values) {
            if (texts) {
                c.texts.push_back(v.is_string() ? v.get<std::string>() : std::string());
            } else if (v.is_number()) {
                c.numbers.push_back(v.get<double>());
            } else if (v.is_null()) {
                c.numbers.push_back(std::numeric_limits<double>::quiet_NaN());
            } else {
                throw Error(source + ": the column '" + name + "' holds " + v.dump() +
                            ", which is neither a number nor text");
            }
        }
        t.columns.push_back(std::move(c));
    }
    (void)t.rows(); // checks that the columns have the same length
    return t;
}

// ---------------------------------------------------------------------------------------------
// CSV

std::string encode_csv(const ResultTable& table, std::size_t rows) {
    std::string out;
    for (const std::string& n : table.notes) {
        out += "# " + one_line(n) + "\n";
    }
    out += "# software version " + std::string(version()) + ", revision " +
           std::string(git_revision()) + "\n";
    for (const std::string& c : provenance_comments(table.provenance)) {
        out += "# " + one_line(c) + "\n";
    }
    if (std::any_of(table.columns.begin(), table.columns.end(),
                    [](const ResultColumn& c) { return !c.unit.empty(); })) {
        out += "# units:";
        for (std::size_t c = 0; c < table.columns.size(); ++c) {
            const std::string& u = table.columns[c].unit;
            out += (c == 0 ? " " : ", ") + (u.empty() ? std::string("-") : one_line(u));
        }
        out += "\n";
    }
    for (std::size_t c = 0; c < table.columns.size(); ++c) {
        out += (c == 0 ? "" : ",") + csv_field(table.columns[c].name);
    }
    out += "\n";
    for (std::size_t r = 0; r < rows; ++r) {
        for (std::size_t c = 0; c < table.columns.size(); ++c) {
            if (c > 0) {
                out += ',';
            }
            const ResultColumn& column = table.columns[c];
            if (column.kind == ResultColumn::Kind::text) {
                out += csv_field(column.texts[r]);
            } else {
                append_number(out, column.numbers[r]);
            }
        }
        out += '\n';
    }
    return out;
}

/// The records of CSV text: fields split at commas, quoted fields with their quotes doubled
/// (and line breaks within them). Comment lines (beginning with '#') go into `comments`.
std::vector<std::vector<std::string>> csv_records(std::string_view text,
                                                  std::vector<std::string>& comments,
                                                  std::vector<int>& lines) {
    std::vector<std::vector<std::string>> out;
    std::size_t i = 0;
    int line = 1;
    while (i < text.size()) {
        if (text[i] == '#') {
            std::size_t end = text.find('\n', i);
            if (end == std::string_view::npos) {
                end = text.size();
            }
            std::string_view c = text.substr(i + 1, end - i - 1);
            if (!c.empty() && c.back() == '\r') {
                c.remove_suffix(1);
            }
            if (!c.empty() && c.front() == ' ') {
                c.remove_prefix(1);
            }
            comments.emplace_back(c);
            i = end + 1;
            ++line;
            continue;
        }
        if (text[i] == '\n' || text[i] == '\r') {
            line += text[i] == '\n' ? 1 : 0;
            ++i;
            continue;
        }
        std::vector<std::string> record;
        std::string field;
        bool quoted = false;
        lines.push_back(line);
        while (i < text.size()) {
            const char c = text[i];
            if (quoted) {
                if (c == '"') {
                    if (i + 1 < text.size() && text[i + 1] == '"') {
                        field += '"';
                        ++i;
                    } else {
                        quoted = false;
                    }
                } else {
                    line += c == '\n' ? 1 : 0;
                    field += c;
                }
                ++i;
            } else if (c == '"') {
                quoted = true;
                ++i;
            } else if (c == ',') {
                record.push_back(std::move(field));
                field.clear();
                ++i;
            } else if (c == '\n' || c == '\r') {
                break;
            } else {
                field += c;
                ++i;
            }
        }
        record.push_back(std::move(field));
        out.push_back(std::move(record));
    }
    return out;
}

/// The number in a CSV field (all of it), or nothing. An empty field has no value: NaN.
std::optional<double> csv_number(const std::string& field) {
    if (field.empty()) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    char* stop = nullptr;
    const double x = std::strtod(field.c_str(), &stop);
    if (stop != field.c_str() + field.size()) {
        return std::nullopt;
    }
    return x;
}

ResultTable decode_csv(std::string_view text, const std::string& source) {
    std::vector<std::string> comments;
    std::vector<int> lines;
    const auto records = csv_records(text, comments, lines);
    if (records.empty()) {
        throw Error(source + " holds no column names");
    }
    ResultTable t;
    std::vector<std::string> units;
    for (const std::string& c : comments) {
        if (c.starts_with("units:")) {
            std::string_view rest = std::string_view(c).substr(6);
            while (!rest.empty()) {
                const std::size_t comma = rest.find(',');
                std::string_view u = rest.substr(0, comma);
                while (!u.empty() && u.front() == ' ') {
                    u.remove_prefix(1);
                }
                while (!u.empty() && u.back() == ' ') {
                    u.remove_suffix(1);
                }
                units.emplace_back(u == "-" ? std::string_view() : u);
                if (comma == std::string_view::npos) {
                    break;
                }
                rest = rest.substr(comma + 1);
            }
        } else {
            if (c.starts_with("recorder: ") && t.name.empty()) {
                t.name = c.substr(10);
            }
            t.notes.push_back(c);
        }
    }
    const std::vector<std::string>& header = records.front();
    for (std::size_t r = 1; r < records.size(); ++r) {
        if (records[r].size() != header.size()) {
            throw Error(source + ", line " + std::to_string(lines[r]) + ": " +
                        std::to_string(records[r].size()) + " values for " +
                        std::to_string(header.size()) + " columns");
        }
    }
    for (std::size_t c = 0; c < header.size(); ++c) {
        ResultColumn column;
        column.name = header[c];
        if (c < units.size()) {
            column.unit = units[c];
        }
        bool numbers = true;
        for (std::size_t r = 1; r < records.size() && numbers; ++r) {
            const auto x = csv_number(records[r][c]);
            if (x) {
                column.numbers.push_back(*x);
            } else {
                numbers = false;
            }
        }
        if (!numbers) {
            column.kind = ResultColumn::Kind::text;
            column.numbers.clear();
            for (std::size_t r = 1; r < records.size(); ++r) {
                column.texts.push_back(records[r][c]);
            }
        }
        t.columns.push_back(std::move(column));
    }
    return t;
}

// ---------------------------------------------------------------------------------------------
// Little-endian bytes

void put_u32(std::string& out, std::uint32_t v) {
    for (int k = 0; k < 4; ++k) {
        out += static_cast<char>((v >> (8 * k)) & 0xFFu);
    }
}

void put_u64(std::string& out, std::uint64_t v) {
    for (int k = 0; k < 8; ++k) {
        out += static_cast<char>((v >> (8 * k)) & 0xFFu);
    }
}

void put_doubles(std::string& out, const std::vector<double>& values, std::size_t first,
                 std::size_t count) {
    out.reserve(out.size() + 8 * count);
    for (std::size_t k = first; k < first + count; ++k) {
        put_u64(out, std::bit_cast<std::uint64_t>(values[k]));
    }
}

// ---------------------------------------------------------------------------------------------
// Parquet (the Apache Parquet format, with its metadata in Thrift's compact protocol)

/// Writes Thrift's compact protocol: field headers carry the difference to the previous
/// field's number, integers are zigzag variable-length, structs end with a stop byte.
class Thrift {
public:
    explicit Thrift(std::string& out) : out_(out) {}

    void i32(int id, std::int32_t v) {
        field(id, 5);
        varint(zigzag(v));
    }
    void i64(int id, std::int64_t v) {
        field(id, 6);
        varint(zigzag(v));
    }
    void binary(int id, std::string_view s) {
        field(id, 8);
        element_binary(s);
    }
    void begin_struct(int id) {
        field(id, 12);
        last_.push_back(0);
    }
    void end_struct() {
        out_ += '\0';
        last_.pop_back();
    }
    void begin_list(int id, int element_type, std::size_t size) {
        field(id, 9);
        if (size < 15) {
            out_ += static_cast<char>((size << 4) | static_cast<std::size_t>(element_type));
        } else {
            out_ += static_cast<char>(0xF0 | element_type);
            varint(size);
        }
    }
    /// Elements of lists.
    void element_i32(std::int32_t v) { varint(zigzag(v)); }
    void element_binary(std::string_view s) {
        varint(s.size());
        out_.append(s);
    }
    void begin_element() { last_.push_back(0); }
    void end_element() { end_struct(); }
    /// Ends the outermost struct.
    void end() { out_ += '\0'; }

    static constexpr int type_i32 = 5;
    static constexpr int type_binary = 8;
    static constexpr int type_struct = 12;

private:
    static std::uint64_t zigzag(std::int64_t v) {
        return (static_cast<std::uint64_t>(v) << 1) ^ static_cast<std::uint64_t>(v >> 63);
    }
    void varint(std::uint64_t v) {
        while (v >= 0x80) {
            out_ += static_cast<char>((v & 0x7F) | 0x80);
            v >>= 7;
        }
        out_ += static_cast<char>(v);
    }
    void field(int id, int type) {
        const int delta = id - last_.back();
        if (delta > 0 && delta <= 15) {
            out_ += static_cast<char>((delta << 4) | type);
        } else {
            out_ += static_cast<char>(type);
            varint(zigzag(id));
        }
        last_.back() = id;
    }

    std::string& out_;
    std::vector<int> last_{0};
};

// Parquet's physical types, encodings and the like (parquet.thrift).
constexpr int parquet_int64 = 2;
constexpr int parquet_double = 5;
constexpr int parquet_byte_array = 6;
constexpr int parquet_required = 0;
constexpr int parquet_utf8 = 0;
constexpr int parquet_plain = 0;
constexpr int parquet_rle = 3;
constexpr int parquet_uncompressed = 0;
constexpr int parquet_data_page = 0;
constexpr std::size_t parquet_page_values = std::size_t{1} << 20;

bool integral(const ResultColumn& c) {
    return c.kind == ResultColumn::Kind::integer &&
           std::all_of(c.numbers.begin(), c.numbers.end(), [](double v) {
               return std::isfinite(v) && v == std::trunc(v) && std::abs(v) < 9.0e18;
           });
}

int parquet_type(const ResultColumn& c) {
    if (c.kind == ResultColumn::Kind::text) {
        return parquet_byte_array;
    }
    return integral(c) ? parquet_int64 : parquet_double;
}

/// The values from `first`, `count` of them, in Parquet's plain encoding.
std::string parquet_values(const ResultColumn& c, int type, std::size_t first, std::size_t count) {
    std::string out;
    if (type == parquet_double) {
        put_doubles(out, c.numbers, first, count);
    } else if (type == parquet_int64) {
        for (std::size_t k = first; k < first + count; ++k) {
            put_u64(out, static_cast<std::uint64_t>(static_cast<std::int64_t>(c.numbers[k])));
        }
    } else {
        for (std::size_t k = first; k < first + count; ++k) {
            const std::string& s = c.texts[k];
            if (s.size() > std::numeric_limits<std::int32_t>::max()) {
                throw Error("a text in the column '" + c.name + "' is too long for Parquet");
            }
            put_u32(out, static_cast<std::uint32_t>(s.size()));
            out += s;
        }
    }
    return out;
}

std::string encode_parquet(const ResultTable& table, std::size_t rows) {
    struct Chunk {
        int type = 0;
        std::int64_t offset = 0;
        std::int64_t size = 0;
    };
    std::string out = "PAR1";
    std::vector<Chunk> chunks;
    for (const ResultColumn& c : table.columns) {
        Chunk chunk;
        chunk.type = parquet_type(c);
        chunk.offset = static_cast<std::int64_t>(out.size());
        std::size_t first = 0;
        do {
            const std::size_t count = std::min(parquet_page_values, rows - first);
            const std::string values = parquet_values(c, chunk.type, first, count);
            if (values.size() > static_cast<std::size_t>(std::numeric_limits<std::int32_t>::max())) {
                throw Error("the column '" + c.name + "' is too large for a Parquet page");
            }
            std::string header;
            Thrift h(header);
            h.i32(1, parquet_data_page);
            h.i32(2, static_cast<std::int32_t>(values.size()));
            h.i32(3, static_cast<std::int32_t>(values.size()));
            h.begin_struct(5);
            h.i32(1, static_cast<std::int32_t>(count));
            h.i32(2, parquet_plain);
            h.i32(3, parquet_rle);
            h.i32(4, parquet_rle);
            h.end_struct();
            h.end();
            out += header;
            out += values;
            first += count;
        } while (first < rows);
        chunk.size = static_cast<std::int64_t>(out.size()) - chunk.offset;
        chunks.push_back(chunk);
    }

    json metadata = {{"name", table.name},
                     {"notes", table.notes},
                     {"software", software()},
                     {"units", units_object(table)}};
    if (!table.provenance.is_null()) {
        metadata["provenance"] = provenance_of(table);
    }

    std::string footer;
    Thrift f(footer);
    f.i32(1, 1); // version
    f.begin_list(2, Thrift::type_struct, table.columns.size() + 1);
    f.begin_element();
    f.binary(4, "schema");
    f.i32(5, static_cast<std::int32_t>(table.columns.size()));
    f.end_element();
    for (std::size_t k = 0; k < table.columns.size(); ++k) {
        f.begin_element();
        f.i32(1, chunks[k].type);
        f.i32(3, parquet_required);
        f.binary(4, table.columns[k].name);
        if (chunks[k].type == parquet_byte_array) {
            f.i32(6, parquet_utf8);
            f.begin_struct(10); // LogicalType
            f.begin_struct(1);  // STRING
            f.end_struct();
            f.end_struct();
        }
        f.end_element();
    }
    f.i64(3, static_cast<std::int64_t>(rows));
    f.begin_list(4, Thrift::type_struct, 1); // one row group
    f.begin_element();
    f.begin_list(1, Thrift::type_struct, table.columns.size());
    std::int64_t total = 0;
    for (std::size_t k = 0; k < table.columns.size(); ++k) {
        f.begin_element();
        f.i64(2, chunks[k].offset);
        f.begin_struct(3); // ColumnMetaData
        f.i32(1, chunks[k].type);
        f.begin_list(2, Thrift::type_i32, 2);
        f.element_i32(parquet_plain);
        f.element_i32(parquet_rle);
        f.begin_list(3, Thrift::type_binary, 1);
        f.element_binary(table.columns[k].name);
        f.i32(4, parquet_uncompressed);
        f.i64(5, static_cast<std::int64_t>(rows));
        f.i64(6, chunks[k].size);
        f.i64(7, chunks[k].size);
        f.i64(9, chunks[k].offset);
        f.end_struct();
        f.end_element();
        total += chunks[k].size;
    }
    f.i64(2, total);
    f.i64(3, static_cast<std::int64_t>(rows));
    f.end_element();
    f.begin_list(5, Thrift::type_struct, 1); // key-value metadata
    f.begin_element();
    f.binary(1, "flukt");
    f.binary(2, metadata.dump(-1, ' ', false, json::error_handler_t::replace));
    f.end_element();
    f.binary(6, "Flukt version " + std::string(version()));
    f.end();

    out += footer;
    put_u32(out, static_cast<std::uint32_t>(footer.size()));
    out += "PAR1";
    return out;
}

// ---------------------------------------------------------------------------------------------
// MAT (MATLAB's version 5 format)

constexpr std::uint32_t mi_int8 = 1;
constexpr std::uint32_t mi_int32 = 5;
constexpr std::uint32_t mi_uint16 = 4;
constexpr std::uint32_t mi_uint32 = 6;
constexpr std::uint32_t mi_double = 9;
constexpr std::uint32_t mi_matrix = 14;
constexpr std::uint32_t mx_cell = 1;
constexpr std::uint32_t mx_struct = 2;
constexpr std::uint32_t mx_char = 4;
constexpr std::uint32_t mx_double = 6;

/// A data element: its type, its size in bytes, the bytes, padded to 8 bytes.
std::string mat_element(std::uint32_t type, std::string_view data) {
    if (data.size() > std::numeric_limits<std::int32_t>::max()) {
        throw Error("the results are too large for a MAT file (version 5 holds less than 2 GB "
                    "in a variable); write them as Parquet");
    }
    std::string out;
    out.reserve(8 + data.size() + 7);
    put_u32(out, type);
    put_u32(out, static_cast<std::uint32_t>(data.size()));
    out.append(data);
    out.append((8 - data.size() % 8) % 8, '\0');
    return out;
}

/// The start of an array: its flags (class), dimensions and name.
std::string mat_array_head(std::uint32_t mx_class, std::int32_t rows, std::int32_t columns,
                           std::string_view name) {
    std::string flags;
    put_u32(flags, mx_class);
    put_u32(flags, 0);
    std::string dims;
    put_u32(dims, static_cast<std::uint32_t>(rows));
    put_u32(dims, static_cast<std::uint32_t>(columns));
    return mat_element(mi_uint32, flags) + mat_element(mi_int32, dims) +
           mat_element(mi_int8, name);
}

std::int32_t mat_size(std::size_t n) {
    if (n > static_cast<std::size_t>(std::numeric_limits<std::int32_t>::max())) {
        throw Error("the results are too large for a MAT file; write them as Parquet");
    }
    return static_cast<std::int32_t>(n);
}

std::string mat_doubles(const std::vector<double>& values, std::string_view name) {
    std::string data;
    put_doubles(data, values, 0, values.size());
    return mat_element(mi_matrix, mat_array_head(mx_double, mat_size(values.size()), 1, name) +
                                      mat_element(mi_double, data));
}

/// UTF-8 as UTF-16 code units (MATLAB's characters); bytes that are not UTF-8 become U+FFFD.
std::vector<std::uint16_t> utf16(std::string_view s) {
    std::vector<std::uint16_t> out;
    std::size_t i = 0;
    while (i < s.size()) {
        const auto b = static_cast<unsigned char>(s[i]);
        std::uint32_t cp = 0xFFFD;
        std::size_t n = 1;
        if (b < 0x80) {
            cp = b;
        } else if ((b & 0xE0) == 0xC0) {
            n = 2;
            cp = b & 0x1Fu;
        } else if ((b & 0xF0) == 0xE0) {
            n = 3;
            cp = b & 0x0Fu;
        } else if ((b & 0xF8) == 0xF0) {
            n = 4;
            cp = b & 0x07u;
        }
        bool valid = n == 1 ? b < 0x80 : i + n <= s.size();
        for (std::size_t k = 1; valid && k < n; ++k) {
            const auto c = static_cast<unsigned char>(s[i + k]);
            valid = (c & 0xC0) == 0x80;
            cp = (cp << 6) | (c & 0x3Fu);
        }
        if (!valid || cp > 0x10FFFF || (cp >= 0xD800 && cp <= 0xDFFF)) {
            cp = 0xFFFD;
            n = 1;
        }
        if (cp >= 0x10000) {
            cp -= 0x10000;
            out.push_back(static_cast<std::uint16_t>(0xD800 + (cp >> 10)));
            out.push_back(static_cast<std::uint16_t>(0xDC00 + (cp & 0x3FF)));
        } else {
            out.push_back(static_cast<std::uint16_t>(cp));
        }
        i += n;
    }
    return out;
}

std::string mat_text(std::string_view text, std::string_view name) {
    const std::vector<std::uint16_t> units = utf16(text);
    std::string data;
    for (std::uint16_t u : units) {
        data += static_cast<char>(u & 0xFF);
        data += static_cast<char>(u >> 8);
    }
    const std::int32_t n = mat_size(units.size());
    return mat_element(mi_matrix, mat_array_head(mx_char, n == 0 ? 0 : 1, n, name) +
                                      mat_element(mi_uint16, data));
}

std::string mat_texts(const std::vector<std::string>& texts, std::string_view name) {
    std::string body = mat_array_head(mx_cell, mat_size(texts.size()), 1, name);
    for (const std::string& t : texts) {
        body += mat_text(t, "");
    }
    return mat_element(mi_matrix, body);
}

/// A 1-by-1 struct of fields (each an encoded array without a name).
std::string mat_struct(const std::vector<std::pair<std::string, std::string>>& fields,
                       std::string_view name) {
    std::size_t length = 1;
    for (const auto& field : fields) {
        length = std::max(length, field.first.size() + 1);
    }
    std::string body = mat_array_head(mx_struct, 1, 1, name);
    // The field names' length, as a small data element (type and size in one word).
    put_u32(body, mi_int32 | (4u << 16));
    put_u32(body, static_cast<std::uint32_t>(length));
    std::string names;
    for (const auto& field : fields) {
        names += field.first;
        names.append(length - field.first.size(), '\0');
    }
    body += mat_element(mi_int8, names);
    for (const auto& field : fields) {
        body += field.second;
    }
    return mat_element(mi_matrix, body);
}

/// Valid MATLAB names, different from each other, for the columns.
std::vector<std::string> mat_field_names(const ResultTable& table) {
    std::vector<std::string> out;
    std::set<std::string> used;
    for (const ResultColumn& c : table.columns) {
        const std::string base = matlab_name(c.name);
        std::string name = base;
        for (int k = 2; used.contains(name); ++k) {
            const std::string suffix = "_" + std::to_string(k);
            name = base.substr(0, 63 - suffix.size()) + suffix;
        }
        used.insert(name);
        out.push_back(name);
    }
    return out;
}

std::string encode_mat(const ResultTable& table) {
    std::string header = "MATLAB 5.0 MAT-file, written by Flukt " + std::string(version());
    header.resize(116, ' ');
    header.append(8, '\0'); // no subsystem data
    header += '\0';
    header += '\x01'; // version 0x0100
    header += "IM";   // little-endian
    const std::vector<std::string> fields = mat_field_names(table);
    std::vector<std::pair<std::string, std::string>> data;
    std::vector<std::pair<std::string, std::string>> names;
    std::vector<std::pair<std::string, std::string>> units;
    for (std::size_t k = 0; k < table.columns.size(); ++k) {
        const ResultColumn& c = table.columns[k];
        data.emplace_back(fields[k], c.kind == ResultColumn::Kind::text ? mat_texts(c.texts, "")
                                                                        : mat_doubles(c.numbers, ""));
        names.emplace_back(fields[k], mat_text(c.name, ""));
        units.emplace_back(fields[k], mat_text(c.unit, ""));
    }
    const std::string variable = matlab_name(table.name.empty() ? "results" : table.name);
    const std::vector<std::pair<std::string, std::string>> info = {
        {"columns", mat_struct(names, "")},
        {"units", mat_struct(units, "")},
        {"notes", mat_texts(table.notes, "")},
        {"software", mat_text(software().dump(), "")},
        {"provenance",
         mat_text(table.provenance.is_null()
                      ? std::string()
                      : provenance_of(table).dump(-1, ' ', false, json::error_handler_t::replace),
                  "")}};
    return header + mat_struct(data, variable) +
           mat_struct(info, variable.substr(0, 58) + "_info");
}

} // namespace

std::optional<FileFormat> format_of_extension(std::string_view path) {
    const std::size_t slash = path.find_last_of("/\\");
    const std::size_t dot = path.find_last_of('.');
    if (dot == std::string_view::npos || (slash != std::string_view::npos && dot < slash)) {
        return std::nullopt;
    }
    const std::string ext = lower(path.substr(dot));
    for (FileFormat f : {FileFormat::json, FileFormat::csv, FileFormat::parquet, FileFormat::mat}) {
        if (ext == format_extension(f)) {
            return f;
        }
    }
    return std::nullopt;
}

FileFormat format_of(std::string_view path) {
    if (const auto f = format_of_extension(path)) {
        return *f;
    }
    throw Error("the file name '" + std::string(path) +
                "' must end in .json, .csv, .parquet or .mat, which name the formats of results");
}

FileFormat format_named(std::string_view name) {
    const std::string n = lower(name);
    for (FileFormat f : {FileFormat::json, FileFormat::csv, FileFormat::parquet, FileFormat::mat}) {
        if (n == format_name(f)) {
            return f;
        }
    }
    throw Error("there is no format named '" + std::string(name) +
                "'; the formats of results are json, csv, parquet and mat");
}

std::string_view format_name(FileFormat format) noexcept {
    switch (format) {
    case FileFormat::csv:
        return "csv";
    case FileFormat::parquet:
        return "parquet";
    case FileFormat::mat:
        return "mat";
    case FileFormat::json:
        break;
    }
    return "json";
}

std::string_view format_extension(FileFormat format) noexcept {
    switch (format) {
    case FileFormat::csv:
        return ".csv";
    case FileFormat::parquet:
        return ".parquet";
    case FileFormat::mat:
        return ".mat";
    case FileFormat::json:
        break;
    }
    return ".json";
}

bool is_text(FileFormat format) noexcept {
    return format == FileFormat::json || format == FileFormat::csv;
}

std::size_t ResultTable::rows() const {
    const std::size_t n = columns.empty() ? 0 : columns.front().size();
    for (const ResultColumn& c : columns) {
        if (c.size() != n) {
            throw Error("the column '" + c.name + "' of the table '" + name + "' has " +
                        std::to_string(c.size()) + " values, the column '" +
                        columns.front().name + "' " + std::to_string(n));
        }
    }
    return n;
}

const ResultColumn& ResultTable::column(std::string_view column_name) const {
    for (const ResultColumn& c : columns) {
        if (c.name == column_name) {
            return c;
        }
    }
    throw Error("the table '" + name + "' has no column '" + std::string(column_name) + "'");
}

std::string encode(const ResultTable& table, FileFormat format) {
    const std::size_t rows = table.rows();
    switch (format) {
    case FileFormat::csv:
        return encode_csv(table, rows);
    case FileFormat::parquet:
        return encode_parquet(table, rows);
    case FileFormat::mat:
        return encode_mat(table);
    case FileFormat::json:
        break;
    }
    return encode_json(table, rows);
}

ResultTable decode(std::string_view text, FileFormat format, const std::string& source) {
    switch (format) {
    case FileFormat::json:
        return decode_json(text, source);
    case FileFormat::csv:
        return decode_csv(text, source);
    case FileFormat::parquet:
    case FileFormat::mat:
        break;
    }
    throw Error(source + ": Flukt reads results written as JSON or CSV, not as " +
                std::string(format_name(format)));
}

ResultTable recording_table(const Simulation& sim, std::string_view recorder) {
    const Recording& r = sim.results(recorder);
    ResultTable t;
    t.name = r.name;
    t.notes = {"recorder: " + r.name};
    t.provenance = sim.model().provenance;
    for (std::size_t c = 0; c < r.columns.size(); ++c) {
        ResultColumn column;
        column.name = r.columns[c];
        column.unit = c < r.units.size() ? r.units[c] : std::string();
        column.numbers = r.data[c];
        t.columns.push_back(std::move(column));
    }
    return t;
}

std::string matlab_name(std::string_view name) {
    std::string out;
    bool gap = false;
    for (char c : name) {
        const bool valid = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
                           (c >= '0' && c <= '9') || c == '_';
        if (!valid) {
            gap = !out.empty();
            continue;
        }
        if (gap) {
            out += '_';
            gap = false;
        }
        out += c;
    }
    if (out.empty() || !((out[0] >= 'a' && out[0] <= 'z') || (out[0] >= 'A' && out[0] <= 'Z'))) {
        out = "x" + out;
    }
    return out.substr(0, 63);
}

} // namespace flukt
