#pragma once

#include <cctype>
#include <cstdlib>
#include <map>
#include <sstream>
#include <string>
#include <vector>

namespace ainstec::spatial::json {

struct Value {
    enum class Kind { NUL, BOOL, NUMBER, STRING, ARRAY, OBJECT } kind = Kind::NUL;
    bool boolean = false;
    double number = 0;
    std::string text;
    std::vector<Value> array;
    std::map<std::string, Value> object;

    const Value* get(const std::string& key) const {
        auto it = object.find(key);
        return it == object.end() ? nullptr : &it->second;
    }
};

class Parser {
public:
    explicit Parser(const std::string& text) : text_(text) {}

    bool parse(Value& out) {
        skip();
        if (!parse_value(out)) return false;
        skip();
        return pos_ == text_.size();
    }

private:
    void skip() {
        while (pos_ < text_.size() && std::isspace(static_cast<unsigned char>(text_[pos_]))) ++pos_;
    }

    bool parse_value(Value& out) {
        skip();
        if (pos_ >= text_.size()) return false;
        const char c = text_[pos_];
        if (c == '{') return parse_object(out);
        if (c == '[') return parse_array(out);
        if (c == '"') return parse_string(out);
        if (c == 't' || c == 'f') return parse_bool(out);
        if (c == 'n') return parse_null(out);
        return parse_number(out);
    }

    bool parse_object(Value& out) {
        out = {};
        out.kind = Value::Kind::OBJECT;
        ++pos_;
        skip();
        if (pos_ < text_.size() && text_[pos_] == '}') {
            ++pos_;
            return true;
        }
        while (pos_ < text_.size()) {
            Value key;
            if (!parse_string(key)) return false;
            skip();
            if (pos_ >= text_.size() || text_[pos_] != ':') return false;
            ++pos_;
            Value value;
            if (!parse_value(value)) return false;
            out.object.emplace(key.text, std::move(value));
            skip();
            if (pos_ < text_.size() && text_[pos_] == ',') {
                ++pos_;
                continue;
            }
            if (pos_ < text_.size() && text_[pos_] == '}') {
                ++pos_;
                return true;
            }
            return false;
        }
        return false;
    }

    bool parse_array(Value& out) {
        out = {};
        out.kind = Value::Kind::ARRAY;
        ++pos_;
        skip();
        if (pos_ < text_.size() && text_[pos_] == ']') {
            ++pos_;
            return true;
        }
        while (pos_ < text_.size()) {
            Value value;
            if (!parse_value(value)) return false;
            out.array.push_back(std::move(value));
            skip();
            if (pos_ < text_.size() && text_[pos_] == ',') {
                ++pos_;
                continue;
            }
            if (pos_ < text_.size() && text_[pos_] == ']') {
                ++pos_;
                return true;
            }
            return false;
        }
        return false;
    }

    bool parse_string(Value& out) {
        if (pos_ >= text_.size() || text_[pos_] != '"') return false;
        ++pos_;
        out = {};
        out.kind = Value::Kind::STRING;
        while (pos_ < text_.size()) {
            const char c = text_[pos_++];
            if (c == '"') return true;
            if (c == '\\' && pos_ < text_.size()) {
                const char e = text_[pos_++];
                if (e == '"' || e == '\\' || e == '/') out.text.push_back(e);
                else if (e == 'n') out.text.push_back('\n');
                else if (e == 't') out.text.push_back('\t');
                else out.text.push_back(e);
            } else {
                out.text.push_back(c);
            }
        }
        return false;
    }

    bool parse_bool(Value& out) {
        out = {};
        out.kind = Value::Kind::BOOL;
        if (text_.compare(pos_, 4, "true") == 0) {
            out.boolean = true;
            pos_ += 4;
            return true;
        }
        if (text_.compare(pos_, 5, "false") == 0) {
            pos_ += 5;
            return true;
        }
        return false;
    }

    bool parse_null(Value& out) {
        if (text_.compare(pos_, 4, "null") != 0) return false;
        pos_ += 4;
        out = {};
        return true;
    }

    bool parse_number(Value& out) {
        const size_t start = pos_;
        if (pos_ < text_.size() && (text_[pos_] == '-' || text_[pos_] == '+')) ++pos_;
        bool any = false;
        while (pos_ < text_.size() && std::isdigit(static_cast<unsigned char>(text_[pos_]))) {
            any = true;
            ++pos_;
        }
        if (pos_ < text_.size() && text_[pos_] == '.') {
            ++pos_;
            while (pos_ < text_.size() && std::isdigit(static_cast<unsigned char>(text_[pos_]))) {
                any = true;
                ++pos_;
            }
        }
        if (pos_ < text_.size() && (text_[pos_] == 'e' || text_[pos_] == 'E')) {
            ++pos_;
            if (pos_ < text_.size() && (text_[pos_] == '+' || text_[pos_] == '-')) ++pos_;
            while (pos_ < text_.size() && std::isdigit(static_cast<unsigned char>(text_[pos_]))) ++pos_;
        }
        if (!any) return false;
        out = {};
        out.kind = Value::Kind::NUMBER;
        out.number = std::strtod(text_.c_str() + start, nullptr);
        return true;
    }

    const std::string& text_;
    size_t pos_ = 0;
};

inline std::string escape(const std::string& text) {
    std::string out = "\"";
    for (char c : text) {
        if (c == '"' || c == '\\') out.push_back('\\');
        out.push_back(c);
    }
    out.push_back('"');
    return out;
}

} // namespace ainstec::spatial::json
