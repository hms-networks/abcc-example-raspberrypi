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
CFLAGS_WARN  = -Wall
CFLAGS_WARN += -Wpedantic
CFLAGS_WARN += -Wextra
CFLAGS_WARN += -Wdouble-promotion
CFLAGS_WARN += -Wmissing-include-dirs
CFLAGS_WARN += -Wswitch-default
CFLAGS_WARN += -Wswitch-enum
CFLAGS_WARN += -Wunused-parameter
CFLAGS_WARN += -Wfloat-equal
CFLAGS_WARN += -Wundef
CFLAGS_WARN += -Wshadow
CFLAGS_WARN += -Wunsafe-loop-optimizations
CFLAGS_WARN += -Wbad-function-cast
CFLAGS_WARN += -Wcast-qual
CFLAGS_WARN += -Wmissing-declarations
CFLAGS_WARN += -Wstrict-prototypes
CFLAGS_WARN += -Wold-style-definition
CFLAGS_WARN += -Waggregate-return
CFLAGS_WARN += -Wlogical-op
CFLAGS_WARN += -Wconversion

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

.PHONY: all release debug clean
all: release

#-----------------------------------------------------------------------------
# Release build.
#-----------------------------------------------------------------------------
release: $(OBJS_RELEASE)
	$(CC) $(CFLAGS_COMMON) $(CFLAGS_RELEASE) $(INCLUDES) -o build/release/$(TARGET) $(OBJS_RELEASE) $(LIBS)

#-----------------------------------------------------------------------------
# Debug build.
#-----------------------------------------------------------------------------
debug: $(OBJS_DEBUG)
	$(CC) $(CFLAGS_COMMON) $(CFLAGS_DEBUG) $(INCLUDES) -o build/debug/$(TARGET) $(OBJS_DEBUG) $(LIBS)
	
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
	$(CC) $(CFLAGS_COMMON) $(CFLAGS_RELEASE) $(INCLUDES) -c $< -o $@

build/debug/%.o: %.c
	$(CC) $(CFLAGS_COMMON) $(CFLAGS_DEBUG) $(INCLUDES) -c $< -o $@

#-----------------------------------------------------------------------------
# Include the dependency files (missing files are ignored on the first build).
#-----------------------------------------------------------------------------
-include $(DEPS)

clean:
	$(RM) -r build
