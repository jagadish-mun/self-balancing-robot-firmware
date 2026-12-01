#include <gtest/gtest.h>

// Step 1 wiring check: proves GoogleTest + warnings + sanitizers build and run.
TEST(Smoke, BuildAndTestHarnessWork) { EXPECT_EQ(1 + 1, 2); }
