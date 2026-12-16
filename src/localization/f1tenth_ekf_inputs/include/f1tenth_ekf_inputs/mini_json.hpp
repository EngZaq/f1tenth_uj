// Minimal JSON reader / writer helpers (no third-party dependency: the Jetson's Humble has no nlohmann-json).
// Acceptance follows Python's json.loads (strict): whitespace " \t\n\r", NaN / Infinity / -Infinity, raw control
// characters in strings refused, trailing data refused, duplicate keys: the last one wins (as a Python dict).
#pragma once

#include <string>
#include <utility>
#include <vector>

namespace mini_json
{

struct Value
{
  enum Type { Null, Bool, Number, String, Array, Object };
  Type type = Null;
  bool b = false;
  double num = 0.0;
  std::string str;
  std::vector<Value> arr;
  std::vector<std::pair<std::string, Value>> obj;   // insertion order

  // Object member, the LAST one with this key (Python dict semantics); nullptr if absent or not an object.
  const Value * get(const std::string & key) const;
};

// true and out filled on success; false (and *err) on any syntax error.
bool parse(const std::string & text, Value & out, std::string * err = nullptr);

// JSON string literal (with quotes) for s.
std::string quote(const std::string & s);

// Shortest text that reads back to exactly x (%.17g); "NaN" / "Infinity" / "-Infinity" like Python json.dumps.
std::string number(double x);

}  // namespace mini_json
