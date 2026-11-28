"""Regenerate versioned CoACD inputs, reusing compatible upstream resources.

Accepts the same arguments as regenerate_assets.py. Previous versions remain
intact; --update-config pins the newly generated version after success.
"""
import sys
from regenerate_assets import main

if __name__ == "__main__":
    sys.argv.extend(["--force-resource", "collision_coacd"])
    main()
