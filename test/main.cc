#include <unistd.h>

#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <string>
#include <system_error>

#include "shift/core/gpu/device.h"
#include "test/contact/contact_record.h"
#include "gtest/gtest.h"
#include "test/options.h"

int main(int argc, char** argv) {
  shift::core::gpu::ConfigureDriverEnvironment(); // before any Vulkan call
  /* a temporary directory of this process's own (testing::TempDir), so
  that shards running in parallel do not write the same files */
  std::error_code error;
  const char* tmpdir = std::getenv("TMPDIR");
  const std::filesystem::path own =
    std::filesystem::path(tmpdir && *tmpdir ? tmpdir : "/tmp") /
    ("shift-test-" + std::to_string(getpid()));
  if(std::filesystem::create_directories(own, error) || !error) {
    setenv("TEST_TMPDIR", own.c_str(), 1);
  }
  bool help = false;
  for(int i = 1; i < argc; i++) {
    const std::string arg = argv[i];
    help = help || arg == "-h" || arg == "--help" || arg == "-?";
  }
  ::testing::InitGoogleTest(&argc, argv);
  if(help) {
    /* googletest printed its own */
    shift::test::Options::PrintHelp(std::cout);
    std::filesystem::remove_all(own, error);
    return 0;
  }
  std::string options_error;
  if(!shift::test::Options::Parse(argc, argv, options_error)) {
    std::fprintf(stderr, "shift-test: %s\n", options_error.c_str());
    return 2;
  }
  shift::test::InstallContactRecorder();
  int ret = RUN_ALL_TESTS();
  std::filesystem::remove_all(own, error);
  return ret;
}
