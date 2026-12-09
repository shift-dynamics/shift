#ifndef SHIFT_TEST_OPTIONS_H_
#define SHIFT_TEST_OPTIONS_H_

#include <ostream>
#include <string>

namespace shift::test {

/**
 * The options of shift-test, besides googletest's own (which
 * testing::InitGoogleTest takes out of argv first): --time-span,
 * --gpu-required, --gpu-device, --vulkan-validation and --contact-record,
 * read with argagg; shift-test --help describes them after googletest's.
 */
class Options {
public:
  /*! \brief read the options from argv, removing them; false, with why in
   * error, for one that is not known or lacks its value */
  static bool Parse(int& argc, char** argv, std::string& error);

  /*! \brief the --help of these options */
  static void PrintHelp(std::ostream& out);

  /*! \brief the --time-span given; 0 for none */
  static double get_time_span() {
    return time_span_;
  }

  static bool is_gpu_required() {
    return gpu_required_;
  }

  /*! \brief the --contact-record directory; empty for none */
  static const std::string& get_contact_record() {
    return contact_record_;
  }

private:
  static double time_span_;
  static bool gpu_required_;
  static std::string contact_record_;
};

}  // namespace shift::test

#endif  // SHIFT_TEST_OPTIONS_H_
