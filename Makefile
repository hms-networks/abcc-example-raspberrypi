#-----------------------------------------------------------------------------
# Define the C compiler to use.
#-----------------------------------------------------------------------------
CC = gcc

#-----------------------------------------------------------------------------
# Define any compile-time flags.
#-----------------------------------------------------------------------------
CFLAGS_RELEASE = -O2
CFLAGS_DEBUG = -g -Og
CFLAGS_CSTANDARD = c99

#-----------------------------------------------------------------------------
# Compiler warning switches.
#
# None are enabled by default. To enable some, pass them on the
# command line, e.g.:
#   make CFLAGS_WARN="-Wall -Wextra"
#-----------------------------------------------------------------------------
CFLAGS_WARN =

CFLAGS_DEFINE = -D_GNU_SOURCE

#-----------------------------------------------------------------------------
# Common compile-time flags used by all build configurations.
#
# -MMD: Emit a .d dependency file alongside all .o object files,
#       listing all headers that source includes
# -MP:  Emit a "phony target" for each header, preventing errors if
#       a header is deleted
#-----------------------------------------------------------------------------
CFLAGS_COMMON = $(CFLAGS_WARN) -std=$(CFLAGS_CSTANDARD) $(CFLAGS_DEFINE) -MMD -MP

#-----------------------------------------------------------------------------
# Build output verbosity.
#
# By default only a short progress line per step is printed. The compiler
# warnings themselves are still shown. To see the complete compiler and
# linker command lines, run e.g.:
#   make V=1
#-----------------------------------------------------------------------------
V ?= 0
ifeq ($(V),1)
Q =
else
Q = @
endif

#-----------------------------------------------------------------------------
# Define the C source files.
#-----------------------------------------------------------------------------
SRCS  = src/main.c
SRCS += src/abcc_adaptation/abcc_hardware_abstraction.c
SRCS += src/example_application/abcc_network_data_parameters.c
SRCS += src/example_application/implemented_callback_functions.c
SRCS += src/example_application/Logprint/logprint.c

#-----------------------------------------------------------------------------
# Include path for the configurable .h header files of the project.
#-----------------------------------------------------------------------------
INCLUDES = -I./src/abcc_adaptation

#-----------------------------------------------------------------------------
# Define any libraries to link into executable.
#-----------------------------------------------------------------------------
LIBS  = -lgpiod
LIBS += -lpthread

#-----------------------------------------------------------------------------
# Store the path to the Anybus CompactCom Driver API directory.
#-----------------------------------------------------------------------------
ABCC_API_DIR := ./lib/abcc-driver-api

#-----------------------------------------------------------------------------
# Include the Anybus CompactCom Driver API makefile.
#-----------------------------------------------------------------------------
include $(ABCC_API_DIR)/abcc-driver-api.mk

#-----------------------------------------------------------------------------
# Define the executable file.
#-----------------------------------------------------------------------------
TARGET = raspberry_pi_example_project

#-----------------------------------------------------------------------------
# Object and dependency files per build configuration.
#
# Each build configuration (debug/release) gets its own subdirectory so
# that objects built with different flags never mix.
#-----------------------------------------------------------------------------
OBJS_RELEASE = $(SRCS:%.c=build/release/%.o)
OBJS_DEBUG   = $(SRCS:%.c=build/debug/%.o)
DEPS = $(OBJS_RELEASE:.o=.d) $(OBJS_DEBUG:.o=.d)

#-----------------------------------------------------------------------------
# Progress output.
#
# Every object file is one build step and the final link is the last one, so
# the percentage reaches 100% at the link step. The step number of each object
# file is stored as a target-specific variable (STEP) when the makefile is
# parsed.
#
# progress(text): print "[ nn%] text" for the current target's step.
#-----------------------------------------------------------------------------
TOTAL_STEPS := $(words $(SRCS) link)

progress = @printf '[%3d%%] %s\n' $$(( $(STEP) * 100 / $(TOTAL_STEPS) )) '$(1)'

STEP_COUNT :=
define register_release_step
$(1): STEP := $(words $(STEP_COUNT) x)
STEP_COUNT += x
endef
$(foreach obj,$(OBJS_RELEASE),$(eval $(call register_release_step,$(obj))))

STEP_COUNT :=
define register_debug_step
$(1): STEP := $(words $(STEP_COUNT) x)
STEP_COUNT += x
endef
$(foreach obj,$(OBJS_DEBUG),$(eval $(call register_debug_step,$(obj))))

release: STEP := $(TOTAL_STEPS)
debug:   STEP := $(TOTAL_STEPS)

.PHONY: all release debug clean
all: release

#-----------------------------------------------------------------------------
# Release build.
#-----------------------------------------------------------------------------
release: $(OBJS_RELEASE)
	$(call progress,Linking C executable build/release/$(TARGET))
	$(Q)$(CC) $(CFLAGS_COMMON) $(CFLAGS_RELEASE) $(INCLUDES) $(CFLAGS) $(LDFLAGS) -o build/release/$(TARGET) $(OBJS_RELEASE) $(LIBS)
	$(call progress,Built target $(TARGET))

#-----------------------------------------------------------------------------
# Debug build.
#-----------------------------------------------------------------------------
debug: $(OBJS_DEBUG)
	$(call progress,Linking C executable build/debug/$(TARGET))
	$(Q)$(CC) $(CFLAGS_COMMON) $(CFLAGS_DEBUG) $(INCLUDES) $(CFLAGS) $(LDFLAGS) -o build/debug/$(TARGET) $(OBJS_DEBUG) $(LIBS)
	$(call progress,Built target $(TARGET))

#-----------------------------------------------------------------------------
# All directories needed to hold the object files, collected via $(dir ...)
#-----------------------------------------------------------------------------
OBJDIRS := $(sort $(dir $(OBJS_RELEASE) $(OBJS_DEBUG)))

# Create the build directories (order-only prerequisites of the objects).
$(OBJDIRS):
	@mkdir -p $@

# Attach each directory as an order-only prerequisite to the objects in it.
$(OBJS_RELEASE): | $(sort $(dir $(OBJS_RELEASE)))
$(OBJS_DEBUG):   | $(sort $(dir $(OBJS_DEBUG)))

#-----------------------------------------------------------------------------
# Pattern rules for building .o object files from .c source files.
#
# One rule per build configuration is required because pattern rules are
# expanded when the makefile is parsed. They cannot reference
# target-specific variables.
#
# Each rule matches any object file under its respective build directory
# (build/release/ or build/debug/) and locates the corresponding .c file
# by stripping that prefix. This serves all source subdirectories without
# enumerating them individually.
#
# The pattern uses automatic variables:
#   $<        the first prerequisite (the .c source file)
#   $@        the target of the rule (the .o object file)
#-----------------------------------------------------------------------------
build/release/%.o: %.c
	$(call progress,Building C object $(subst /./,/,$@))
	$(Q)$(CC) $(CFLAGS_COMMON) $(CFLAGS_RELEASE) $(INCLUDES) $(CFLAGS) -c $< -o $@

build/debug/%.o: %.c
	$(call progress,Building C object $(subst /./,/,$@))
	$(Q)$(CC) $(CFLAGS_COMMON) $(CFLAGS_DEBUG) $(INCLUDES) $(CFLAGS) -c $< -o $@

#-----------------------------------------------------------------------------
# Include the dependency files (missing files are ignored on the first build).
#-----------------------------------------------------------------------------
-include $(DEPS)

clean:
	$(RM) -r build
