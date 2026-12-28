#ifndef JOY2TWIST_JOY_INPUT_HPP_
#define JOY2TWIST_JOY_INPUT_HPP_

#include <stdexcept>
#include <string>
#include <vector>

namespace joy2twist
{

class JoyInput
{
public:
  enum class Type {
    AXIS,
    BUTTON,
    TRIGGER,
  };

  static constexpr char kTypeAxis = 'A';
  static constexpr char kTypeButton = 'B';
  static constexpr char kTypeTrigger = 'T';
  static constexpr char kInvertedPrefix = '!';

  Type type = Type::AXIS;
  int index = -1;
  bool is_inverted = false;

  static JoyInput from_string(const std::string & input);

  // Parses inputs that are separated by spaces; an empty string gives an empty list
  static std::vector<JoyInput> list_from_string(const std::string & inputs);
};
}  // namespace joy2twist

#endif  // JOY2TWIST_JOY_INPUT_HPP_
