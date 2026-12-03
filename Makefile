# Root convenience wrapper. The firmware itself is built with idf.py; this
# Makefile only drives the host-side car_core unit tests, whose CMake presets
# live in components/car_core/test (CMake binds a presets file to its own
# source tree, so it cannot sit here at the root).

TEST_DIR := components/car_core/test

.PHONY: test test-clean help

help:
	@echo "make test        clean, compile and run the car_core host tests"
	@echo "make test-clean   remove the host test build directory"

# Configure, (clean) build and run every car_core test in dependency order.
test:
	cd $(TEST_DIR) && cmake --workflow --preset test

test-clean:
	rm -rf build-test
