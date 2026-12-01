#include <flukt/core/error.hpp>
#include <flukt/core/expression.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>
#include <cmath>
#include <limits>
#include <locale>
#include <memory>
#include <numbers>
#include <sstream>
#include <utility>

namespace flukt {

namespace {

using Op = Expression::Op;

enum class Fn : std::uint8_t {
    sin,
    cos,
    tan,
    asin,
    acos,
    atan,
    sinh,
    cosh,
    tanh,
    exp,
    log,
    log10,
    sqrt,
    abs,
    floor,
    ceil,
    sign,
    atan2,
    min,
    max,
    hypot,
    pow,
    mod,
    clamp
};

struct FnInfo {
    std::string_view name;
    Fn fn;
    int arity;
};

constexpr std::array<FnInfo, 24> functions{{
    {"sin", Fn::sin, 1},   {"cos", Fn::cos, 1},   {"tan", Fn::tan, 1},
    {"asin", Fn::asin, 1}, {"acos", Fn::acos, 1}, {"atan", Fn::atan, 1},
    {"sinh", Fn::sinh, 1}, {"cosh", Fn::cosh, 1}, {"tanh", Fn::tanh, 1},
    {"exp", Fn::exp, 1},   {"log", Fn::log, 1},   {"log10", Fn::log10, 1},
    {"sqrt", Fn::sqrt, 1}, {"abs", Fn::abs, 1},   {"floor", Fn::floor, 1},
    {"ceil", Fn::ceil, 1}, {"sign", Fn::sign, 1}, {"atan2", Fn::atan2, 2},
    {"min", Fn::min, 2},   {"max", Fn::max, 2},   {"hypot", Fn::hypot, 2},
    {"pow", Fn::pow, 2},   {"mod", Fn::mod, 2},   {"clamp", Fn::clamp, 3},
}};

inline double apply1(Fn f, double a) noexcept {
    switch (f) {
    case Fn::sin:
        return std::sin(a);
    case Fn::cos:
        return std::cos(a);
    case Fn::tan:
        return std::tan(a);
    case Fn::asin:
        return std::asin(a);
    case Fn::acos:
        return std::acos(a);
    case Fn::atan:
        return std::atan(a);
    case Fn::sinh:
        return std::sinh(a);
    case Fn::cosh:
        return std::cosh(a);
    case Fn::tanh:
        return std::tanh(a);
    case Fn::exp:
        return std::exp(a);
    case Fn::log:
        return std::log(a);
    case Fn::log10:
        return std::log10(a);
    case Fn::sqrt:
        return std::sqrt(a);
    case Fn::abs:
        return std::abs(a);
    case Fn::floor:
        return std::floor(a);
    case Fn::ceil:
        return std::ceil(a);
    case Fn::sign:
        return a > 0.0 ? 1.0 : (a < 0.0 ? -1.0 : 0.0);
    default:
        return std::numeric_limits<double>::quiet_NaN();
    }
}

inline double apply2(Fn f, double a, double b) noexcept {
    switch (f) {
    case Fn::atan2:
        return std::atan2(a, b);
    case Fn::min:
        return std::min(a, b);
    case Fn::max:
        return std::max(a, b);
    case Fn::hypot:
        return std::hypot(a, b);
    case Fn::pow:
        return std::pow(a, b);
    case Fn::mod:
        return std::fmod(a, b);
    default:
        return std::numeric_limits<double>::quiet_NaN();
    }
}

inline double apply3(Fn f, double a, double b, double c) noexcept {
    if (f == Fn::clamp) {
        return std::min(std::max(a, b), c);
    }
    return std::numeric_limits<double>::quiet_NaN();
}

inline double apply_unary(Op op, double a) noexcept {
    return op == Op::neg ? -a : (a == 0.0 ? 1.0 : 0.0);
}

inline double apply_binary(Op op, double a, double b) noexcept {
    switch (op) {
    case Op::add:
        return a + b;
    case Op::sub:
        return a - b;
    case Op::mul:
        return a * b;
    case Op::div:
        return a / b;
    case Op::pow:
        return std::pow(a, b);
    case Op::lt:
        return a < b ? 1.0 : 0.0;
    case Op::le:
        return a <= b ? 1.0 : 0.0;
    case Op::gt:
        return a > b ? 1.0 : 0.0;
    case Op::ge:
        return a >= b ? 1.0 : 0.0;
    case Op::eq:
        return a == b ? 1.0 : 0.0;
    case Op::ne:
        return a != b ? 1.0 : 0.0;
    case Op::logical_and:
        return (a != 0.0 && b != 0.0) ? 1.0 : 0.0;
    case Op::logical_or:
        return (a != 0.0 || b != 0.0) ? 1.0 : 0.0;
    default:
        return std::numeric_limits<double>::quiet_NaN();
    }
}

bool parse_number(std::string_view text, double& value) {
#if defined(__cpp_lib_to_chars) && __cpp_lib_to_chars >= 201611L
    const auto result = std::from_chars(text.data(), text.data() + text.size(), value);
    return result.ec == std::errc{} && result.ptr == text.data() + text.size();
#else
    std::istringstream in{std::string(text)};
    in.imbue(std::locale::classic());
    in >> value;
    return !in.fail() && in.peek() == std::char_traits<char>::eof();
#endif
}

// ---------------------------------------------------------------------------------------------
// Syntax tree

struct Node {
    enum class Kind { number, variable, unary, binary, select, call };
    Kind kind = Kind::number;
    double value = 0.0;
    VarRef ref{};
    Op op = Op::push;
    Fn fn = Fn::sin;
    std::vector<std::unique_ptr<Node>> args;
    std::size_t pos = 0;
};

using NodePtr = std::unique_ptr<Node>;

NodePtr make_number(double v, std::size_t pos) {
    auto n = std::make_unique<Node>();
    n->kind = Node::Kind::number;
    n->value = v;
    n->pos = pos;
    return n;
}

// ---------------------------------------------------------------------------------------------
// Tokenizer and parser

enum class Tok { number, name, op, lparen, rparen, comma, end };

struct Token {
    Tok kind = Tok::end;
    std::string_view text;
    double number = 0.0;
    std::size_t pos = 0;
};

bool is_name_start(char c) {
    return std::isalpha(static_cast<unsigned char>(c)) || c == '_';
}
bool is_name_char(char c) {
    return std::isalnum(static_cast<unsigned char>(c)) || c == '_';
}

class Parser {
public:
    Parser(std::string_view text, const VariableTable& vars, const std::string& where)
        : text_(text), vars_(vars), where_(where) {
        advance();
    }

    NodePtr parse_all() {
        NodePtr n = parse_or();
        if (tok_.kind != Tok::end) {
            fail(tok_.pos, "unexpected '" + std::string(tok_.text) + "'");
        }
        return n;
    }

    std::vector<VarRef>& reads() { return reads_; }

    [[noreturn]] void fail(std::size_t pos, const std::string& message) const {
        throw ConfigError(where_, message + ", at character " + std::to_string(pos + 1) + " of \"" +
                                      std::string(text_) + "\"");
    }

private:
    void advance() {
        while (pos_ < text_.size() && std::isspace(static_cast<unsigned char>(text_[pos_]))) {
            ++pos_;
        }
        tok_ = Token{};
        tok_.pos = pos_;
        if (pos_ >= text_.size()) {
            tok_.kind = Tok::end;
            tok_.text = "end of expression";
            return;
        }
        const char c = text_[pos_];
        const char next = pos_ + 1 < text_.size() ? text_[pos_ + 1] : '\0';
        if (std::isdigit(static_cast<unsigned char>(c)) ||
            (c == '.' && std::isdigit(static_cast<unsigned char>(next)))) {
            std::size_t end = pos_;
            while (end < text_.size() && std::isdigit(static_cast<unsigned char>(text_[end]))) {
                ++end;
            }
            if (end < text_.size() && text_[end] == '.') {
                ++end;
                while (end < text_.size() && std::isdigit(static_cast<unsigned char>(text_[end]))) {
                    ++end;
                }
            }
            if (end < text_.size() && (text_[end] == 'e' || text_[end] == 'E')) {
                std::size_t e = end + 1;
                if (e < text_.size() && (text_[e] == '+' || text_[e] == '-')) {
                    ++e;
                }
                if (e < text_.size() && std::isdigit(static_cast<unsigned char>(text_[e]))) {
                    while (e < text_.size() && std::isdigit(static_cast<unsigned char>(text_[e]))) {
                        ++e;
                    }
                    end = e;
                }
            }
            tok_.kind = Tok::number;
            tok_.text = text_.substr(pos_, end - pos_);
            if (!parse_number(tok_.text, tok_.number)) {
                fail(pos_, "'" + std::string(tok_.text) + "' is not a valid number");
            }
            if (end < text_.size() && is_name_start(text_[end])) {
                fail(end,
                     "a number cannot be followed directly by a name; add an operator such as *");
            }
            pos_ = end;
            return;
        }
        if (is_name_start(c)) {
            std::size_t end = pos_;
            while (true) {
                while (end < text_.size() && is_name_char(text_[end])) {
                    ++end;
                }
                if (end + 1 < text_.size() && text_[end] == '.' && is_name_start(text_[end + 1])) {
                    ++end;
                    continue;
                }
                break;
            }
            tok_.text = text_.substr(pos_, end - pos_);
            pos_ = end;
            if (tok_.text == "and" || tok_.text == "or" || tok_.text == "not") {
                tok_.kind = Tok::op;
            } else {
                tok_.kind = Tok::name;
            }
            return;
        }
        static constexpr std::array<std::string_view, 6> two_char{
            "<=", ">=", "==", "!=", "&&", "||"};
        for (std::string_view op : two_char) {
            if (text_.substr(pos_, 2) == op) {
                tok_.kind = Tok::op;
                tok_.text = op;
                pos_ += 2;
                return;
            }
        }
        tok_.text = text_.substr(pos_, 1);
        switch (c) {
        case '(':
            tok_.kind = Tok::lparen;
            break;
        case ')':
            tok_.kind = Tok::rparen;
            break;
        case ',':
            tok_.kind = Tok::comma;
            break;
        case '+':
        case '-':
        case '*':
        case '/':
        case '^':
        case '<':
        case '>':
        case '!':
            tok_.kind = Tok::op;
            break;
        case '=':
            fail(pos_,
                 "'=' is not an operator; use '==' to compare, or '<=' and '>=' for conditions");
        case '&':
            fail(pos_, "use '&&' or 'and' for logical and");
        case '|':
            fail(pos_, "use '||' or 'or' for logical or");
        default:
            fail(pos_, "unexpected character '" + std::string(1, c) + "'");
        }
        ++pos_;
    }

    bool at_op(std::string_view op) const { return tok_.kind == Tok::op && tok_.text == op; }

    NodePtr binary(Op op, NodePtr a, NodePtr b, std::size_t pos) {
        auto n = std::make_unique<Node>();
        n->kind = Node::Kind::binary;
        n->op = op;
        n->pos = pos;
        n->args.push_back(std::move(a));
        n->args.push_back(std::move(b));
        return n;
    }

    NodePtr parse_or() {
        NodePtr left = parse_and();
        while (at_op("||") || at_op("or")) {
            const std::size_t p = tok_.pos;
            advance();
            left = binary(Op::logical_or, std::move(left), parse_and(), p);
        }
        return left;
    }

    NodePtr parse_and() {
        NodePtr left = parse_comparison();
        while (at_op("&&") || at_op("and")) {
            const std::size_t p = tok_.pos;
            advance();
            left = binary(Op::logical_and, std::move(left), parse_comparison(), p);
        }
        return left;
    }

    NodePtr parse_comparison() {
        NodePtr left = parse_additive();
        static constexpr std::array<std::pair<std::string_view, Op>, 6> ops{{
            {"<", Op::lt},
            {"<=", Op::le},
            {">", Op::gt},
            {">=", Op::ge},
            {"==", Op::eq},
            {"!=", Op::ne},
        }};
        for (const auto& [text, op] : ops) {
            if (at_op(text)) {
                const std::size_t p = tok_.pos;
                advance();
                NodePtr right = parse_additive();
                for (const auto& [text2, op2] : ops) {
                    if (at_op(text2)) {
                        fail(tok_.pos, "comparisons cannot be chained; combine them with &&");
                    }
                }
                return binary(op, std::move(left), std::move(right), p);
            }
        }
        return left;
    }

    NodePtr parse_additive() {
        NodePtr left = parse_multiplicative();
        while (at_op("+") || at_op("-")) {
            const Op op = tok_.text == "+" ? Op::add : Op::sub;
            const std::size_t p = tok_.pos;
            advance();
            left = binary(op, std::move(left), parse_multiplicative(), p);
        }
        return left;
    }

    NodePtr parse_multiplicative() {
        NodePtr left = parse_unary();
        while (at_op("*") || at_op("/")) {
            const Op op = tok_.text == "*" ? Op::mul : Op::div;
            const std::size_t p = tok_.pos;
            advance();
            left = binary(op, std::move(left), parse_unary(), p);
        }
        return left;
    }

    NodePtr parse_unary() {
        if (at_op("-") || at_op("!") || at_op("not") || at_op("+")) {
            const std::string_view t = tok_.text;
            const std::size_t p = tok_.pos;
            advance();
            NodePtr operand = parse_unary();
            if (t == "+") {
                return operand;
            }
            auto n = std::make_unique<Node>();
            n->kind = Node::Kind::unary;
            n->op = t == "-" ? Op::neg : Op::logical_not;
            n->pos = p;
            n->args.push_back(std::move(operand));
            return n;
        }
        return parse_power();
    }

    NodePtr parse_power() {
        NodePtr base = parse_primary();
        if (at_op("^")) {
            const std::size_t p = tok_.pos;
            advance();
            return binary(Op::pow, std::move(base), parse_unary(), p);
        }
        return base;
    }

    NodePtr parse_primary() {
        const Token t = tok_;
        switch (t.kind) {
        case Tok::number:
            advance();
            return make_number(t.number, t.pos);
        case Tok::lparen: {
            advance();
            NodePtr inner = parse_or();
            if (tok_.kind != Tok::rparen) {
                fail(tok_.pos,
                     "expected ')' to match the '(' at character " + std::to_string(t.pos + 1));
            }
            advance();
            return inner;
        }
        case Tok::name:
            advance();
            if (tok_.kind == Tok::lparen) {
                return parse_call(t);
            }
            return parse_name(t);
        case Tok::end:
            fail(t.pos, "the expression ends too early");
        default:
            fail(t.pos, "unexpected '" + std::string(t.text) + "'");
        }
    }

    NodePtr parse_name(const Token& t) {
        if (t.text == "pi") {
            return make_number(std::numbers::pi, t.pos);
        }
        if (t.text == "true") {
            return make_number(1.0, t.pos);
        }
        if (t.text == "false") {
            return make_number(0.0, t.pos);
        }
        if (t.text == "inf") {
            return make_number(std::numeric_limits<double>::infinity(), t.pos);
        }
        for (const FnInfo& f : functions) {
            if (t.text == f.name) {
                fail(t.pos, "'" + std::string(f.name) + "' is a function; call it as " +
                                std::string(f.name) + "(...)");
            }
        }
        const auto ref = vars_.try_resolve(t.text);
        if (!ref) {
            std::string message = "unknown variable '" + std::string(t.text) + "'";
            try {
                (void)vars_.resolve(t.text, where_);
            } catch (const ConfigError& e) {
                message = e.message();
            }
            fail(t.pos, message);
        }
        if (ref->size != 1) {
            const VariableInfo& info = vars_[ref->variable];
            const auto& comps = VariableTable::component_names(info.shape);
            fail(t.pos, "'" + std::string(t.text) + "' is a " + std::string(to_string(info.shape)) +
                            "; use one of its components, such as " + std::string(t.text) + "." +
                            comps.front());
        }
        const bool known = std::any_of(reads_.begin(), reads_.end(),
                                       [&](const VarRef& r) { return r.offset == ref->offset; });
        if (!known) {
            reads_.push_back(*ref);
        }
        auto n = std::make_unique<Node>();
        n->kind = Node::Kind::variable;
        n->ref = *ref;
        n->pos = t.pos;
        return n;
    }

    NodePtr parse_call(const Token& name) {
        advance(); // '('
        std::vector<NodePtr> args;
        if (tok_.kind != Tok::rparen) {
            while (true) {
                args.push_back(parse_or());
                if (tok_.kind == Tok::comma) {
                    advance();
                    continue;
                }
                break;
            }
        }
        if (tok_.kind != Tok::rparen) {
            fail(tok_.pos,
                 "expected ',' or ')' in the arguments of '" + std::string(name.text) + "'");
        }
        advance();

        if (name.text == "if") {
            if (args.size() != 3) {
                fail(name.pos,
                     "if(condition, a, b) takes 3 arguments, not " + std::to_string(args.size()));
            }
            auto n = std::make_unique<Node>();
            n->kind = Node::Kind::select;
            n->pos = name.pos;
            n->args = std::move(args);
            return n;
        }
        for (const FnInfo& f : functions) {
            if (name.text == f.name) {
                if (static_cast<int>(args.size()) != f.arity) {
                    fail(name.pos, "'" + std::string(f.name) + "' takes " +
                                       std::to_string(f.arity) +
                                       (f.arity == 1 ? " argument" : " arguments") + ", not " +
                                       std::to_string(args.size()));
                }
                auto n = std::make_unique<Node>();
                n->kind = Node::Kind::call;
                n->fn = f.fn;
                n->pos = name.pos;
                n->args = std::move(args);
                return n;
            }
        }
        std::vector<std::string> names{"if"};
        for (const FnInfo& f : functions) {
            names.emplace_back(f.name);
        }
        fail(name.pos,
             "unknown function '" + std::string(name.text) + "'." + did_you_mean(name.text, names));
    }

    std::string_view text_;
    const VariableTable& vars_;
    const std::string& where_;
    std::size_t pos_ = 0;
    Token tok_;
    std::vector<VarRef> reads_;
};

// ---------------------------------------------------------------------------------------------
// Constant folding

bool all_numbers(const Node& n) {
    return std::all_of(n.args.begin(), n.args.end(),
                       [](const NodePtr& a) { return a->kind == Node::Kind::number; });
}

void fold(NodePtr& n) {
    for (NodePtr& a : n->args) {
        fold(a);
    }
    if (n->args.empty() || !all_numbers(*n)) {
        return;
    }
    double v = 0.0;
    switch (n->kind) {
    case Node::Kind::unary:
        v = apply_unary(n->op, n->args[0]->value);
        break;
    case Node::Kind::binary:
        v = apply_binary(n->op, n->args[0]->value, n->args[1]->value);
        break;
    case Node::Kind::select:
        v = n->args[0]->value != 0.0 ? n->args[1]->value : n->args[2]->value;
        break;
    case Node::Kind::call:
        if (n->args.size() == 1) {
            v = apply1(n->fn, n->args[0]->value);
        } else if (n->args.size() == 2) {
            v = apply2(n->fn, n->args[0]->value, n->args[1]->value);
        } else {
            v = apply3(n->fn, n->args[0]->value, n->args[1]->value, n->args[2]->value);
        }
        break;
    default:
        return;
    }
    n = make_number(v, n->pos);
}

} // namespace

// ---------------------------------------------------------------------------------------------
// Code generation

class ExpressionBuilder {
public:
    static Expression build(const NodePtr& root, std::vector<VarRef> reads, std::string text,
                            const Parser& parser) {
        Expression e;
        e.code_.clear();
        e.constants_.clear();
        e.text_ = std::move(text);
        e.reads_ = std::move(reads);
        int depth = 0, max_depth = 0;
        emit(*root, e, depth, max_depth);
        if (max_depth > Expression::max_stack) {
            parser.fail(0, "the expression is too deeply nested");
        }
        return e;
    }

    static Condition build_condition(NodePtr root, std::vector<VarRef> reads, std::string text,
                                     const Parser& parser, const VariableTable& vars) {
        Condition c;
        c.text_ = text;
        const bool comparison =
            root->kind == Node::Kind::binary &&
            (root->op == Op::lt || root->op == Op::le || root->op == Op::gt || root->op == Op::ge);
        if (root->kind == Node::Kind::binary && (root->op == Op::eq || root->op == Op::ne)) {
            parser.fail(root->pos, "a condition cannot use == or !=, because a value that changes "
                                   "continuously is never hit exactly; use <= or >=");
        }
        if (comparison) {
            const bool rising = root->op == Op::gt || root->op == Op::ge; // left - right >= 0
            c.comparison_ = true;
            c.strict_ = root->op == Op::gt || root->op == Op::lt;
            NodePtr left = std::move(root->args[0]);
            NodePtr right = std::move(root->args[1]);
            // A rising threshold: "v >= c" or "c <= v".
            const Node& var_side = rising ? *left : *right;
            const Node& const_side = rising ? *right : *left;
            if (var_side.kind == Node::Kind::variable && var_side.ref.component < 0 &&
                vars[var_side.ref.variable].shape == Shape::scalar &&
                const_side.kind == Node::Kind::number) {
                c.threshold_ = Condition::Threshold{var_side.ref.variable, const_side.value};
            }
            auto g = std::make_unique<Node>();
            g->kind = Node::Kind::binary;
            g->op = Op::sub;
            g->pos = root->pos;
            if (rising) {
                g->args.push_back(std::move(left));
                g->args.push_back(std::move(right));
            } else {
                g->args.push_back(std::move(right));
                g->args.push_back(std::move(left));
            }
            fold(g);
            c.g_ = build(g, std::move(reads), std::move(text), parser);
        } else {
            // g = if(condition, 1, -1)
            auto g = std::make_unique<Node>();
            g->kind = Node::Kind::select;
            g->pos = root->pos;
            g->args.push_back(std::move(root));
            g->args.push_back(make_number(1.0, 0));
            g->args.push_back(make_number(-1.0, 0));
            fold(g);
            c.g_ = build(g, std::move(reads), std::move(text), parser);
        }
        return c;
    }

private:
    static void emit(const Node& n, Expression& e, int& depth, int& max_depth) {
        auto push = [&](Op op, std::int32_t arg) {
            e.code_.push_back({op, arg});
        };
        switch (n.kind) {
        case Node::Kind::number:
            e.constants_.push_back(n.value);
            push(Op::push, static_cast<std::int32_t>(e.constants_.size() - 1));
            max_depth = std::max(max_depth, ++depth);
            return;
        case Node::Kind::variable:
            push(Op::load, n.ref.offset);
            max_depth = std::max(max_depth, ++depth);
            return;
        case Node::Kind::unary:
            emit(*n.args[0], e, depth, max_depth);
            push(n.op, 0);
            return;
        case Node::Kind::binary:
            emit(*n.args[0], e, depth, max_depth);
            emit(*n.args[1], e, depth, max_depth);
            push(n.op, 0);
            --depth;
            return;
        case Node::Kind::select:
            for (const auto& a : n.args) {
                emit(*a, e, depth, max_depth);
            }
            push(Op::select, 0);
            depth -= 2;
            return;
        case Node::Kind::call:
            for (const auto& a : n.args) {
                emit(*a, e, depth, max_depth);
            }
            push(n.args.size() == 1 ? Op::call1 : (n.args.size() == 2 ? Op::call2 : Op::call3),
                 static_cast<std::int32_t>(n.fn));
            depth -= static_cast<int>(n.args.size()) - 1;
            return;
        }
    }
};

Expression::Expression() : code_{{Op::push, 0}}, constants_{0.0} {}

Expression Expression::constant(double value) {
    Expression e;
    e.constants_[0] = value;
    return e;
}

Expression Expression::compile(std::string_view text, const VariableTable& vars,
                               const std::string& where) {
    Parser parser(text, vars, where);
    NodePtr root = parser.parse_all();
    fold(root);
    return ExpressionBuilder::build(root, std::move(parser.reads()), std::string(text), parser);
}

Condition Condition::compile(std::string_view text, const VariableTable& vars,
                             const std::string& where) {
    Parser parser(text, vars, where);
    NodePtr root = parser.parse_all();
    fold(root);
    return ExpressionBuilder::build_condition(std::move(root), std::move(parser.reads()),
                                              std::string(text), parser, vars);
}

Expression::Pattern Expression::pattern() const noexcept {
    using K = Pattern::Kind;
    Pattern p;
    const auto n = code_.size();
    auto is = [&](std::size_t i, Op op) {
        return code_[i].op == op;
    };
    auto constant_at = [&](std::size_t i) {
        return constants_[static_cast<std::size_t>(code_[i].arg)];
    };
    if (n == 1 && is(0, Op::load)) {
        p = {K::copy, code_[0].arg, -1, 0.0};
    } else if (n == 2 && is(0, Op::load) && is(1, Op::neg)) {
        p = {K::negate, code_[0].arg, -1, 0.0};
    } else if (n == 3 && is(2, Op::mul) && is(0, Op::push) && is(1, Op::load)) {
        p = {K::scale, code_[1].arg, -1, constant_at(0)};
    } else if (n == 3 && is(2, Op::mul) && is(0, Op::load) && is(1, Op::push)) {
        p = {K::scale, code_[0].arg, -1, constant_at(1)};
    } else if (n == 3 && is(0, Op::load) && is(1, Op::load)) {
        if (is(2, Op::mul)) {
            p = {K::product, code_[0].arg, code_[1].arg, 0.0};
        } else if (is(2, Op::add)) {
            p = {K::sum, code_[0].arg, code_[1].arg, 0.0};
        } else if (is(2, Op::sub)) {
            p = {K::difference, code_[0].arg, code_[1].arg, 0.0};
        }
    }
    return p;
}

bool Expression::is_constant() const noexcept {
    return code_.size() == 1 && code_[0].op == Op::push;
}

double Expression::constant_value() const noexcept {
    return constants_[static_cast<std::size_t>(code_[0].arg)];
}

double Expression::evaluate(std::span<const double> v) const noexcept {
    double stack[max_stack];
    int sp = -1;
    const double* k = constants_.data();
    for (const Instr& in : code_) {
        switch (in.op) {
        case Op::push:
            stack[++sp] = k[in.arg];
            break;
        case Op::load:
            stack[++sp] = v[in.arg];
            break;
        case Op::neg:
            stack[sp] = -stack[sp];
            break;
        case Op::logical_not:
            stack[sp] = stack[sp] == 0.0 ? 1.0 : 0.0;
            break;
        case Op::add:
            --sp;
            stack[sp] += stack[sp + 1];
            break;
        case Op::sub:
            --sp;
            stack[sp] -= stack[sp + 1];
            break;
        case Op::mul:
            --sp;
            stack[sp] *= stack[sp + 1];
            break;
        case Op::div:
            --sp;
            stack[sp] /= stack[sp + 1];
            break;
        case Op::select:
            sp -= 2;
            stack[sp] = stack[sp] != 0.0 ? stack[sp + 1] : stack[sp + 2];
            break;
        case Op::call1:
            stack[sp] = apply1(static_cast<Fn>(in.arg), stack[sp]);
            break;
        case Op::call2:
            --sp;
            stack[sp] = apply2(static_cast<Fn>(in.arg), stack[sp], stack[sp + 1]);
            break;
        case Op::call3:
            sp -= 2;
            stack[sp] = apply3(static_cast<Fn>(in.arg), stack[sp], stack[sp + 1], stack[sp + 2]);
            break;
        default:
            --sp;
            stack[sp] = apply_binary(in.op, stack[sp], stack[sp + 1]);
            break;
        }
    }
    return stack[0];
}

std::vector<int> Expression::load_slots() const {
    std::vector<int> out;
    for (const Instr& in : code_) {
        if (in.op == Op::load) {
            out.push_back(in.arg);
        }
    }
    return out;
}

namespace {

/// The rate of a function of one argument, given the argument a and its rate da.
double rate1(Fn f, double a, double da) noexcept {
    if (da == 0.0) {
        return 0.0;
    }
    switch (f) {
    case Fn::sin:
        return std::cos(a) * da;
    case Fn::cos:
        return -std::sin(a) * da;
    case Fn::tan: {
        const double c = std::cos(a);
        return da / (c * c);
    }
    case Fn::asin:
        return da / std::sqrt(1.0 - a * a);
    case Fn::acos:
        return -da / std::sqrt(1.0 - a * a);
    case Fn::atan:
        return da / (1.0 + a * a);
    case Fn::sinh:
        return std::cosh(a) * da;
    case Fn::cosh:
        return std::sinh(a) * da;
    case Fn::tanh: {
        const double t = std::tanh(a);
        return (1.0 - t * t) * da;
    }
    case Fn::exp:
        return std::exp(a) * da;
    case Fn::log:
        return da / a;
    case Fn::log10:
        return da / (a * std::numbers::ln10);
    case Fn::sqrt:
        return da / (2.0 * std::sqrt(a));
    case Fn::abs:
        return a > 0.0 ? da : (a < 0.0 ? -da : 0.0);
    default: // floor, ceil, sign
        return 0.0;
    }
}

/// The rate of a^b.
double power_rate(double a, double b, double da, double db) noexcept {
    double r = 0.0;
    if (da != 0.0) {
        r += b * std::pow(a, b - 1.0) * da;
    }
    if (db != 0.0) {
        r += std::pow(a, b) * std::log(a) * db;
    }
    return r;
}

double rate2(Fn f, double a, double b, double da, double db) noexcept {
    switch (f) {
    case Fn::atan2: {
        const double d = a * a + b * b;
        return d > 0.0 ? (b * da - a * db) / d : 0.0;
    }
    case Fn::min:
        return b < a ? db : da;
    case Fn::max:
        return a < b ? db : da;
    case Fn::hypot: {
        const double h = std::hypot(a, b);
        return h > 0.0 ? (a * da + b * db) / h : 0.0;
    }
    case Fn::pow:
        return power_rate(a, b, da, db);
    case Fn::mod:
        return da - std::trunc(a / b) * db;
    default:
        return 0.0;
    }
}

} // namespace

double Expression::rate(std::span<const double> v,
                        std::span<const double> load_rates) const noexcept {
    double vals[max_stack];
    double rates[max_stack];
    int sp = -1;
    int load = 0;
    const double* k = constants_.data();
    for (const Instr& in : code_) {
        switch (in.op) {
        case Op::push:
            ++sp;
            vals[sp] = k[in.arg];
            rates[sp] = 0.0;
            break;
        case Op::load:
            ++sp;
            vals[sp] = v[in.arg];
            rates[sp] = load_rates[load++];
            break;
        case Op::neg:
            vals[sp] = -vals[sp];
            rates[sp] = -rates[sp];
            break;
        case Op::logical_not:
            vals[sp] = vals[sp] == 0.0 ? 1.0 : 0.0;
            rates[sp] = 0.0;
            break;
        case Op::add:
            --sp;
            vals[sp] += vals[sp + 1];
            rates[sp] += rates[sp + 1];
            break;
        case Op::sub:
            --sp;
            vals[sp] -= vals[sp + 1];
            rates[sp] -= rates[sp + 1];
            break;
        case Op::mul:
            --sp;
            rates[sp] = rates[sp] * vals[sp + 1] + vals[sp] * rates[sp + 1];
            vals[sp] *= vals[sp + 1];
            break;
        case Op::div: {
            --sp;
            const double q = vals[sp] / vals[sp + 1];
            rates[sp] = (rates[sp] - q * rates[sp + 1]) / vals[sp + 1];
            vals[sp] = q;
            break;
        }
        case Op::pow:
            --sp;
            rates[sp] = power_rate(vals[sp], vals[sp + 1], rates[sp], rates[sp + 1]);
            vals[sp] = std::pow(vals[sp], vals[sp + 1]);
            break;
        case Op::select: {
            sp -= 2;
            const int chosen = vals[sp] != 0.0 ? sp + 1 : sp + 2;
            vals[sp] = vals[chosen];
            rates[sp] = rates[chosen];
            break;
        }
        case Op::call1:
            rates[sp] = rate1(static_cast<Fn>(in.arg), vals[sp], rates[sp]);
            vals[sp] = apply1(static_cast<Fn>(in.arg), vals[sp]);
            break;
        case Op::call2:
            --sp;
            rates[sp] =
                rate2(static_cast<Fn>(in.arg), vals[sp], vals[sp + 1], rates[sp], rates[sp + 1]);
            vals[sp] = apply2(static_cast<Fn>(in.arg), vals[sp], vals[sp + 1]);
            break;
        case Op::call3: {
            // clamp(a, low, high) = min(max(a, low), high)
            sp -= 2;
            const double a = vals[sp], low = vals[sp + 1], high = vals[sp + 2];
            const double m = std::max(a, low);
            const double dm = a < low ? rates[sp + 1] : rates[sp];
            rates[sp] = high < m ? rates[sp + 2] : dm;
            vals[sp] = apply3(static_cast<Fn>(in.arg), a, low, high);
            break;
        }
        default: // comparisons and logical operators
            --sp;
            vals[sp] = apply_binary(in.op, vals[sp], vals[sp + 1]);
            rates[sp] = 0.0;
            break;
        }
    }
    return rates[0];
}

} // namespace flukt
