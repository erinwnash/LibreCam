"""Opens the batch wizard (double-click on Windows, or `python wizard.pyw`)."""

import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from librecam_batch.gui import main  # noqa: E402

main()
