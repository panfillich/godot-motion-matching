#!/usr/bin/env python
import os
import sys
from pathlib import Path
from methods import print_error

from SCons.Environment import Environment
from SCons.Variables import Variables
from SCons.Script import ARGUMENTS

libname = "gdmotionmatching"
projectdir = "addons/motion_matching"
double_api_file = "extension_api/extension_api_double.json"

if ARGUMENTS.get("precision", "single") == "double":
    ARGUMENTS["custom_api_file"] = double_api_file
    print("Using double precision API file: {}".format(double_api_file))
    
localEnv = Environment(tools=["default"], PLATFORM="")

customs = ["custom.py"]
customs = [os.path.abspath(path) for path in customs]

opts = Variables(customs, ARGUMENTS)
opts.Update(localEnv)

Help(opts.GenerateHelpText(localEnv))

env = localEnv.Clone()

submodule_initialized = False
dir_name = 'godot-cpp'
if os.path.isdir(dir_name):
    if os.listdir(dir_name):
        submodule_initialized = True

if not submodule_initialized:
    print_error("""godot-cpp is not available within this folder, as Git submodules haven't been initialized.
Run the following command to download godot-cpp:

    git submodule update --init --recursive""")
    sys.exit(1)

env = SConscript("godot-cpp/SConstruct", {"env": env, "customs": customs})

env.Append(CPPPATH=["src/"])
sources = Glob("src/*.cpp")
sources += Glob("src/algo/*.cpp")
sources += Glob("src/editor/*.cpp")
sources += Glob("src/features/*.cpp")
sources += Glob("src/math/*.cpp")
sources += Glob("src/modifiers/*.cpp")

if env["target"] in ["editor", "template_debug"]:
    try:
        doc_data = env.GodotCPPDocData("src/gen/doc_data.gen.cpp", source=Glob("doc_classes/*.xml"))
        sources.append(doc_data)
    except AttributeError:
        print("Not including class reference as we're targeting a pre-4.3 baseline.")

suffix = env["suffix"].replace(".dev", "")
file = "{}{}{}".format(libname, suffix, env["SHLIBSUFFIX"])
filepath = ""

if env["platform"] == "macos" or env["platform"] == "ios":
    filepath = "{}.framework/".format(env["platform"])
    file = "{}.{}.{}".format(libname, env["platform"], env["target"])

libraryfile = "bin/{}/{}lib{}".format(env["platform"], filepath, file)
library = env.SharedLibrary(
    libraryfile,
    source=sources,
)

copy = env.InstallAs("{}/bin/{}/{}lib{}".format(projectdir, env["platform"], filepath, file), library)

default_args = [library, copy]
Default(*default_args)

# Unit tests (design D5): a doctest program over the Godot-free units. It
# links no engine code, launches no Godot and writes only under bin/tests/, so
# the shipped DLL set and the default template build are untouched.
# Run with `scons test`; the target is always executed (no up-to-date shortcut).
test_env = env.Clone()
test_env["LIBS"] = []
test_env["LIBPATH"] = []
test_env.Append(CPPPATH=["src/", "tests/vendor/", "godot-cpp/include/"])
# The toolchain builds without exceptions, so doctest must be told that fatal
# assertions are allowed to abort a test instead of throwing.
test_env.Append(CPPDEFINES=["DOCTEST_CONFIG_NO_EXCEPTIONS_BUT_WITH_ALL_ASSERTS"])
# The two units are also compiled into the extension, so the test objects get a
# distinct target path: same source, different environment, no target collision.
test_objects = [
    test_env.Object("bin/tests/obj/selection_decision", "src/selection_decision.cpp"),
    test_env.Object("bin/tests/obj/intent_delta", "src/intent_delta.cpp"),
    test_env.Object("bin/tests/obj/transition_carry_policy", "src/transition_carry_policy.cpp"),
    test_env.Object("bin/tests/obj/dead_blending_policy", "src/dead_blending_policy.cpp"),
    test_env.Object("bin/tests/obj/inertialization_policy", "src/inertialization_policy.cpp"),
    test_env.Object("bin/tests/obj/query_driver_policy", "src/query_driver_policy.cpp"),
    test_env.Object("bin/tests/obj/test_main", "tests/test_main.cpp"),
    test_env.Object("bin/tests/obj/selection_decision_test", "tests/selection_decision_test.cpp"),
    test_env.Object("bin/tests/obj/intent_delta_test", "tests/intent_delta_test.cpp"),
    test_env.Object("bin/tests/obj/transition_carry_policy_test", "tests/transition_carry_policy_test.cpp"),
    test_env.Object("bin/tests/obj/dead_blending_policy_test", "tests/dead_blending_policy_test.cpp"),
    test_env.Object("bin/tests/obj/inertialization_policy_test", "tests/inertialization_policy_test.cpp"),
    test_env.Object("bin/tests/obj/query_driver_policy_test", "tests/query_driver_policy_test.cpp"),
    test_env.Object("bin/tests/obj/query_diagnostics_test", "tests/query_diagnostics_test.cpp"),
    test_env.Object("bin/tests/obj/raw_pose_normalization_test", "tests/raw_pose_normalization_test.cpp"),
    test_env.Object("bin/tests/obj/mm_feature_test", "tests/mm_feature_test.cpp"),
]
test_program = test_env.Program("bin/tests/mm_tests", test_objects)
test_run = test_env.Command("bin/tests/mm_tests.passed", test_program, test_program[0].abspath)
Alias("test", test_run)
