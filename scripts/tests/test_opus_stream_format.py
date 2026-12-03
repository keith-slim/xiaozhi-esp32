import pathlib
import shutil
import subprocess
import tempfile
import unittest


ROOT = pathlib.Path(__file__).resolve().parents[2]


@unittest.skipUnless(shutil.which("g++"), "requires a host C++ compiler")
class OpusStreamFormatTest(unittest.TestCase):
    def test_supported_and_invalid_formats(self):
        source = r"""
#include "main/audio/opus_stream_format.h"
static_assert(IsOpusDecodeFormatSupported(8000, 5));
static_assert(IsOpusDecodeFormatSupported(16000, 20));
static_assert(IsOpusDecodeFormatSupported(24000, 60));
static_assert(IsOpusDecodeFormatSupported(48000, 120));
static_assert(!IsOpusDecodeFormatSupported(0, 60));
static_assert(!IsOpusDecodeFormatSupported(24000, 0));
static_assert(!IsOpusDecodeFormatSupported(24000, 30));
static_assert(!IsOpusDecodeFormatSupported(1000000000, 60));
int main() {}
"""
        with tempfile.TemporaryDirectory() as directory:
            filename = pathlib.Path(directory, "opus_stream_format.cc")
            filename.write_text(source, encoding="utf-8")
            subprocess.run(
                ["g++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
                 "-fsyntax-only", "-I", str(ROOT), str(filename)],
                check=True,
            )
