ifneq ($(origin PROFILE),undefined)
$(error PROFILE has been removed. Omit it to build PectinMetal)
endif

export PECTIN_GRAPHICS_DIAGNOSTICS ?= 0
ifneq ($(PECTIN_GRAPHICS_DIAGNOSTICS),0)
ifneq ($(PECTIN_GRAPHICS_DIAGNOSTICS),1)
$(error PECTIN_GRAPHICS_DIAGNOSTICS must be 0 or 1)
endif
endif
export PECTIN_INPUTS ?= $(CURDIR)/inputs
export PECTIN_OUTPUT := $(CURDIR)/build/output

# Intel apps need Rosetta 2. Build the Metal plug-in for them if Apple's package is there.
INTEL := $(if $(wildcard $(PECTIN_INPUTS)/apple/RosettaUpdateAuto.pkg),x86_64)
# The tests of that plug-in run on this Mac, so they need Rosetta here as well.
INTEL_TESTS := $(if $(wildcard /Library/Apple/usr/libexec/oah/libRosettaRuntime),$(INTEL))
BUNDLE := $(PECTIN_OUTPUT)/Library/GPUBundles/PectinMetal.bundle
.PHONY: all runtime graphics mesa llvm timebase verify test test-drivers test-metal test-wifi
all: runtime
runtime: graphics timebase
	python3 -B kernel/build.py
	python3 -B tests/runtime.py

graphics: mesa llvm
	# Only pectin-prepare can certify a matching installer build.
	$(RM) "$(PECTIN_OUTPUT)/sources.sha256" "$(PECTIN_OUTPUT)/installer.json"
	bash graphics/build.sh
	$(if $(INTEL),bash graphics/build.sh $(INTEL))
	python3 -B graphics/metal/build.py $(if $(INTEL),--intel)

mesa:
	bash third_party/mesa/build.sh
	$(if $(INTEL),bash third_party/mesa/build.sh $(INTEL))

llvm:
	$(if $(INTEL),bash third_party/llvm/build.sh)

timebase:
	bash third_party/tf-a/build.sh

verify:
	python3 -B tests/runtime.py

test: verify test-notices test-fileset test-drivers test-wifi test-metal test-metal-intel test-graphics test-hevc test-boot

.PHONY: test-notices
test-notices:
	python3 -B -m unittest discover -s tests -p test_notices.py

.PHONY: test-boot
test-boot:
	python3 -B tests/test_boot.py

.PHONY: test-fileset
test-fileset:
	python3 -B -m unittest discover -s tests -p test_fileset.py
	python3 -B -m unittest discover -s tests -p test_bindings.py
	python3 -B -m unittest discover -s tests -p test_tree.py
	python3 -B -m unittest discover -s tests -p test_apple_usb.py
	python3 -B -m unittest discover -s tests -p test_heat_sensor.py
	python3 -B -m unittest discover -s tests -p test_host_kext.py

.PHONY: test-graphics test-hevc
test-graphics:
	bash tests/graphics.sh

test-hevc:
	mkdir -p build/tests/hevc
	cmp drivers/video/hevcfe.h media/hevc/lib/hevcfe.h
	cmp drivers/video/hevc_uapi.h media/hevc/src/hevc_uapi.h
	xcrun clang -std=c11 -O2 -Wall -Wextra -Werror tests/hevc/layout.c drivers/video/hevc_layout.c -o build/tests/hevc/layout
	build/tests/hevc/layout
	xcrun clang -std=c11 -O1 -g -fsanitize=address,undefined -Wall -Wextra -Werror tests/hevc/pace.c media/hevc/src/pace.c -o build/tests/hevc/pace
	build/tests/hevc/pace
	sh tests/hevc/overlap.sh
	xcrun clang -std=c11 -O2 -Wall -Werror -Wl,-dead_strip tests/hevc/contexts.c -o build/tests/hevc/contexts
	build/tests/hevc/contexts > build/tests/hevc/commands.bin
	echo "54275254834fd5f567a91b9a421090b597b3dc8b226cddf354bf04d9a8e46d1d  build/tests/hevc/commands.bin" | shasum -c
	xcrun clang -O2 -fobjc-arc tests/hevc/sand.m tests/hevc/sand.c -o build/tests/hevc/sand -framework Foundation -framework CoreVideo -framework CoreFoundation -framework QuartzCore
	build/tests/hevc/sand 4000 check
	# Only runs on a Pi: compares what the camera processor makes of a film with sand.c.
	xcrun clang -target arm64-apple-macos15.0 -O2 -fobjc-arc -Wall -Wextra -Werror tests/hevc/converted.m tests/hevc/sand.c \
		media/hevc/src/engine.c media/hevc/src/pace.c media/hevc/src/kept.c drivers/video/hevc_layout.c media/hevc/lib/params.c \
		media/hevc/lib/slice.c media/hevc/lib/decoder.c media/hevc/lib/emit.c -o build/tests/hevc/converted \
		-framework Foundation -framework AVFoundation -framework CoreMedia -framework CoreVideo -framework IOSurface -framework IOKit

test-drivers:
	bash tests/drivers.sh

test-wifi:
	bash tests/wifi.sh

.PHONY: test-slice
test-slice:
	mkdir -p build/tests/metal
	xcrun clang++ -std=c++20 -Wall -Wextra -Werror tests/metal/test_slice.cpp -o build/tests/metal/test-slice
	build/tests/metal/test-slice

test-metal: test-slice
	bash tests/metal.sh "$(BUNDLE)/Contents/MacOS/PectinMetal"

.PHONY: test-metal-intel
test-metal-intel:
	$(if $(INTEL_TESTS),bash tests/metal.sh "$(BUNDLE)/Contents/MacOS/PectinMetal" $(INTEL_TESTS))

.PHONY: test-cpu
test-cpu:
	python3 -B tests/cpu/run.py
