"""M1 Python import smoke for the Bazel-generated drdds interfaces."""

import os

import drdds


def main():
    assert drdds.NavCmd.__name__ == "NavCmd"
    assert drdds.MotionState.__name__ == "MotionState"
    print("OK", sorted(drdds.__all__) if hasattr(drdds, "__all__") else "drdds")


if __name__ == "__main__":
    main()
