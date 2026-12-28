#include "joy2twist/joy_input.hpp"

#include <sstream>

namespace joy2twist
{
JoyInput JoyInput::from_string(const std::string & input)
{
  JoyInput joy_input;
  if (input.length() < 2) {
    throw std::invalid_argument("Invalid joy input string: " + input);
  }

  auto it = input.begin();

  if (*it == JoyInput::kInvertedPrefix) {
    joy_input.is_inverted = true;
    ++it;
  }

  // Determine the type of input
  switch (*it++) {
    case JoyInput::kTypeAxis:
      joy_input.type = JoyInput::Type::AXIS;
      break;

    case JoyInput::kTypeButton:
      joy_input.type = JoyInput::Type::BUTTON;
      break;

    case JoyInput::kTypeTrigger:
      joy_input.type = JoyInput::Type::TRIGGER;
      break;

    default:
      throw std::invalid_argument("Invalid joy input string: " + input);
  }

  try {
    // take rest of the string from iterator and convert it to an integer
    joy_input.index = std::stoi(input.substr(it - input.begin()));
  } catch (const std::invalid_argument & e) {
    throw std::invalid_argument("Invalid joy input string: " + input);
  }

  return joy_input;
}

std::vector<JoyInput> JoyInput::list_from_string(const std::string & inputs)
{
  std::vector<JoyInput> joy_inputs;
  std::istringstream stream(inputs);
  for (std::string input; stream >> input;) {
    joy_inputs.push_back(from_string(input));
  }

  return joy_inputs;
}
}  // namespace joy2twist
