"""Software-in-the-loop test bench for the C controller in ../firmware.

The plant (LCL filter, DC link, brake chopper, Thevenin grid), the test
scenarios and the pass/fail metrics are Python ports of the MATLAB files in
src/ and tests/. The controller under test is the compiled C library, loaded
with ctypes, so the bench exercises the same code that would be flashed to
the microcontroller.
"""
