#include "f1tenth_ekf_inputs/mini_json.hpp"

#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace mini_json
{

const Value * Value::get(const std::string & key) const
{
  if (type != Object) {
    return nullptr;
  }
  const Value * found = nullptr;
  for (const auto & kv : obj) {
    if (kv.first == key) {
      found = &kv.second;
    }
  }
  return found;
}

namespace
{

struct Parser
{
  const std::string & s;
  size_t i = 0;
  std::string err;

  explicit Parser(const std::string & text)
  : s(text) {}

  bool fail(const char * what)
  {
    if (err.empty()) {
      err = std::string(what) + " at " + std::to_string(i);
    }
    return false;
  }

  void ws()
  {
    while (i < s.size() && (s[i] == ' ' || s[i] == '\t' || s[i] == '\n' || s[i] == '\r')) {
      ++i;
    }
  }

  bool lit(const char * word)
  {
    const size_t n = std::strlen(word);
    if (s.compare(i, n, word) == 0) {
      i += n;
      return true;
    }
    return false;
  }

  static int hexval(char c)
  {
    if (c >= '0' && c <= '9') {return c - '0';}
    if (c >= 'a' && c <= 'f') {return c - 'a' + 10;}
    if (c >= 'A' && c <= 'F') {return c - 'A' + 10;}
    return -1;
  }

  static void utf8(unsigned cp, std::string & out)
  {
    if (cp < 0x80) {
      out += static_cast<char>(cp);
    } else if (cp < 0x800) {
      out += static_cast<char>(0xC0 | (cp >> 6));
      out += static_cast<char>(0x80 | (cp & 0x3F));
    } else if (cp < 0x10000) {
      out += static_cast<char>(0xE0 | (cp >> 12));
      out += static_cast<char>(0x80 | ((cp >> 6) & 0x3F));
      out += static_cast<char>(0x80 | (cp & 0x3F));
    } else {
      out += static_cast<char>(0xF0 | (cp >> 18));
      out += static_cast<char>(0x80 | ((cp >> 12) & 0x3F));
      out += static_cast<char>(0x80 | ((cp >> 6) & 0x3F));
      out += static_cast<char>(0x80 | (cp & 0x3F));
    }
  }

  bool hex4(unsigned & cp)
  {
    if (i + 4 > s.size()) {return fail("short \\u escape");}
    cp = 0;
    for (int k = 0; k < 4; ++k) {
      const int h = hexval(s[i + k]);
      if (h < 0) {return fail("bad \\u escape");}
      cp = cp * 16 + static_cast<unsigned>(h);
    }
    i += 4;
    return true;
  }

  bool string(std::string & out)
  {
    if (i >= s.size() || s[i] != '"') {return fail("expected string");}
    ++i;
    while (true) {
      if (i >= s.size()) {return fail("unterminated string");}
      const unsigned char c = static_cast<unsigned char>(s[i]);
      if (c == '"') {
        ++i;
        return true;
      }
      if (c < 0x20) {return fail("control character in string");}   // Python strict=True
      if (c != '\\') {
        out += static_cast<char>(c);
        ++i;
        continue;
      }
      ++i;
      if (i >= s.size()) {return fail("unterminated escape");}
      const char e = s[i++];
      switch (e) {
        case '"': out += '"'; break;
        case '\\': out += '\\'; break;
        case '/': out += '/'; break;
        case 'b': out += '\b'; break;
        case 'f': out += '\f'; break;
        case 'n': out += '\n'; break;
        case 'r': out += '\r'; break;
        case 't': out += '\t'; break;
        case 'u': {
            unsigned cp = 0;
            if (!hex4(cp)) {return false;}
            if (cp >= 0xD800 && cp <= 0xDBFF && i + 1 < s.size() && s[i] == '\\' && s[i + 1] == 'u') {
              const size_t save = i;
              i += 2;
              unsigned lo = 0;
              if (hex4(lo) && lo >= 0xDC00 && lo <= 0xDFFF) {
                cp = 0x10000 + ((cp - 0xD800) << 10) + (lo - 0xDC00);
              } else {
                i = save;
                err.clear();
              }
            }
            utf8(cp, out);
            break;
          }
        default:
          return fail("invalid escape");
      }
    }
  }

  bool number(double & out)
  {
    const size_t start = i;
    if (i < s.size() && s[i] == '-') {++i;}
    if (i < s.size() && s[i] == '0') {
      ++i;
    } else if (i < s.size() && s[i] >= '1' && s[i] <= '9') {
      while (i < s.size() && std::isdigit(static_cast<unsigned char>(s[i]))) {++i;}
    } else {
      return fail("bad number");
    }
    if (i + 1 < s.size() && s[i] == '.' && std::isdigit(static_cast<unsigned char>(s[i + 1]))) {
      ++i;
      while (i < s.size() && std::isdigit(static_cast<unsigned char>(s[i]))) {++i;}
    }
    if (i < s.size() && (s[i] == 'e' || s[i] == 'E')) {
      size_t j = i + 1;
      if (j < s.size() && (s[j] == '+' || s[j] == '-')) {++j;}
      if (j < s.size() && std::isdigit(static_cast<unsigned char>(s[j]))) {
        i = j;
        while (i < s.size() && std::isdigit(static_cast<unsigned char>(s[i]))) {++i;}
      }
    }
    out = std::strtod(s.substr(start, i - start).c_str(), nullptr);
    return true;
  }

  bool value(Value & v, int depth)
  {
    if (depth > 200) {return fail("too deep");}
    ws();
    if (i >= s.size()) {return fail("expected value");}
    const char c = s[i];
    if (c == '{') {
      v.type = Value::Object;
      ++i;
      ws();
      if (i < s.size() && s[i] == '}') {
        ++i;
        return true;
      }
      while (true) {
        ws();
        std::string key;
        if (!string(key)) {return false;}
        ws();
        if (i >= s.size() || s[i] != ':') {return fail("expected ':'");}
        ++i;
        Value member;
        if (!value(member, depth + 1)) {return false;}
        v.obj.emplace_back(std::move(key), std::move(member));
        ws();
        if (i < s.size() && s[i] == ',') {
          ++i;
          continue;
        }
        if (i < s.size() && s[i] == '}') {
          ++i;
          return true;
        }
        return fail("expected ',' or '}'");
      }
    }
    if (c == '[') {
      v.type = Value::Array;
      ++i;
      ws();
      if (i < s.size() && s[i] == ']') {
        ++i;
        return true;
      }
      while (true) {
        Value item;
        if (!value(item, depth + 1)) {return false;}
        v.arr.push_back(std::move(item));
        ws();
        if (i < s.size() && s[i] == ',') {
          ++i;
          continue;
        }
        if (i < s.size() && s[i] == ']') {
          ++i;
          return true;
        }
        return fail("expected ',' or ']'");
      }
    }
    if (c == '"') {
      v.type = Value::String;
      return string(v.str);
    }
    if (lit("null")) {v.type = Value::Null; return true;}
    if (lit("true")) {v.type = Value::Bool; v.b = true; return true;}
    if (lit("false")) {v.type = Value::Bool; v.b = false; return true;}
    if (lit("NaN")) {v.type = Value::Number; v.num = std::nan(""); return true;}
    if (lit("Infinity")) {v.type = Value::Number; v.num = HUGE_VAL; return true;}
    if (lit("-Infinity")) {v.type = Value::Number; v.num = -HUGE_VAL; return true;}
    v.type = Value::Number;
    return number(v.num);
  }
};

}  // namespace

bool parse(const std::string & text, Value & out, std::string * err)
{
  Parser p(text);
  Value v;
  bool ok = p.value(v, 0);
  if (ok) {
    p.ws();
    if (p.i != text.size()) {
      ok = p.fail("extra data");
    }
  }
  if (!ok) {
    if (err) {*err = p.err;}
    return false;
  }
  out = std::move(v);
  return true;
}

std::string quote(const std::string & s)
{
  std::string o = "\"";
  for (const char ch : s) {
    const unsigned char c = static_cast<unsigned char>(ch);
    switch (c) {
      case '"': o += "\\\""; break;
      case '\\': o += "\\\\"; break;
      case '\n': o += "\\n"; break;
      case '\r': o += "\\r"; break;
      case '\t': o += "\\t"; break;
      default:
        if (c < 0x20) {
          char buf[8];
          std::snprintf(buf, sizeof(buf), "\\u%04x", c);
          o += buf;
        } else {
          o += static_cast<char>(c);
        }
    }
  }
  return o + "\"";
}

std::string number(double x)
{
  if (std::isnan(x)) {return "NaN";}
  if (std::isinf(x)) {return x > 0 ? "Infinity" : "-Infinity";}
  char buf[40];
  std::snprintf(buf, sizeof(buf), "%.17g", x);
  return buf;
}

}  // namespace mini_json
