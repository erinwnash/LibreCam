# librecam_batch

Find plates, write run files, run them. Standard library only (Python 3.9+ with Tk for the window).

```
python -m librecam_batch gui                          # the wizard
python -m librecam_batch crawl D:/shots -o run.json   # find plates below a folder, write a run file
python -m librecam_batch run run.json                 # run it with `librecam batch`
```

On Windows `wizard.pyw` opens the wizard with a double click. The run-file format and what the robust
tracking does are in [docs/batch.md](../../docs/batch.md). Tests: `python -m unittest discover -s tests -t .`
from this folder.

Reserved for later: an `exports` list per job, for the 2D points exporter and others; the run file
already accepts it and the batch lists it in its summary.
