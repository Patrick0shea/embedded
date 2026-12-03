# Root convenience wrapper. The firmware itself is built with idf.py; this
# Makefile only drives the host-side car_core unit tests, whose CMake presets
# live in components/car_core/test (CMake binds a presets file to its own
# source tree, so it cannot sit here at the root).

TEST_DIR := components/car_core/test

.PHONY: test test-asan test-release test-clean help

help:
	@echo "make test          Debug build, run car_core host tests"
	@echo "make test-asan     AddressSanitizer + UBSan build, run tests"
	@echo "make test-release  Release (-O3 -DNDEBUG) build, run tests"
	@echo "make test-clean    remove the host test build directories"

# Each target configures, clean-builds and runs every test in dependency order.
test:
	cd $(TEST_DIR) && cmake --workflow --preset test

test-asan:
	cd $(TEST_DIR) && cmake --workflow --preset test-asan

test-release:
	cd $(TEST_DIR) && cmake --workflow --preset test-release

test-clean:
	rm -rf build-test build-test-asan build-test-release
