#ifndef JOY2TWIST_JOY_INPUT_HPP_
#define JOY2TWIST_JOY_INPUT_HPP_

#include <stdexcept>
#include <string>

namespace joy2twist
{

class JoyInput
{
public:
  enum class Type {
    AXIS,
    BUTTON,
    UNUSED,
  };

  static constexpr char kTypeAxis = 'A';
  static constexpr char kTypeButton = 'B';
  static constexpr char kInvertedPrefix = '!';

  Type type = Type::AXIS;
  int index = -1;
  bool is_inverted = false;

  static JoyInput from_string(const std::string & input);

  // Like from_string(), but an empty string is an unused input: it reads as zero and not pressed
  static JoyInput optional_from_string(const std::string & input);
};
}  // namespace joy2twist

#endif  // JOY2TWIST_JOY_INPUT_HPP_
