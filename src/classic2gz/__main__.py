"""Allow ``python -m classic2gz``."""

import sys

from classic2gz.cli import main

if __name__ == "__main__":
    sys.exit(main())
