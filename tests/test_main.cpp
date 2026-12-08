// doctest entry point for the addon's engine-free unit tests (design D5).
// The test target never launches Godot and never initializes the GDExtension.
#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include "vendor/doctest.h"