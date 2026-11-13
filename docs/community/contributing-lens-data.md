# Contributing lens data

> **Draft. Not published.** The data terms in this page need the project owner's approval before
> this page is linked from anywhere public or anyone is invited to submit. Until then it describes
> how the checks work, and nothing in it is an offer to accept submissions.

Lens records in `data/lenses` are priors: starting beliefs with an uncertainty, never exact
descriptions of a particular lens. Measured profiles from the community make those priors better.
This page is how to offer one and what is checked.

## Data terms (proposed, awaiting owner approval)

- You offer the data under **CC0-1.0** (public domain dedication), or another licence that
  `docs/schema/lens_db.v0.schema.json` lists as accepted. Say which in the pull request.
- You must have the right to offer it: the measurements are yours, taken with your own
  equipment, and do not copy another database or a restricted source.
- Submissions can be used, changed, merged with other data and redistributed with the project, and
  cannot be withdrawn from copies already distributed.
- You certify the Developer Certificate of Origin, version 1.1, by adding a `Signed-off-by:` line
  to your commit (`git commit -s`).
- Nothing that identifies you or your machine is part of a submission; see the next section.

## Steps

1. Calibrate the lens (grid views or straight lines) and save the calibration profile.
2. Run the anonymiser on a **copy**. It removes the creation time, your name, your machine's name,
   source file paths and the lens serial number, drops fields it does not know, and replaces paths
   and names in the notes. The copy is marked `anonymised: true`.
3. **Read the anonymised file yourself.** Free text such as notes can still hold something only you
   can judge, such as a production title or a colleague's name.
4. Check it:

   ```bash
   python tools/db/submit_check.py my_profile.json \
       --commit-message .git/COMMIT_EDITMSG --licence CC0-1.0
   ```

5. Open a pull request with the file and a description of how it was measured: the target, the
   number of views, the aperture and focus.

## What the check does

| Check | Fails when |
|---|---|
| schema | the file does not match the calibration profile and lens profile schemas |
| anonymised | the file is not marked anonymised, or a name, machine, time, source path or serial remains, or the notes contain a path or an e-mail address |
| identity | the lens maker, model or the focal length of the setting is missing (a missing mount is a warning) |
| provenance | the values are not `measured` |
| bounds | a parameter is not finite or is implausibly large (`|p| > 10`); the squeeze is outside 0.25 to 4; the covariance is the wrong size, not symmetric, or not positive semi-definite. Parameters above 2 in size, or a missing covariance, are warnings. |
| residual | the fit quality (`calibration.rms_px`) is not recorded, or is above 1 px. Above 0.5 px, and fewer than three views, are warnings. |
| duplicates | the file holds the same lens, setting and numbers as an existing record or another submission. A close match is a warning for the reviewer. |
| sign-off | the commit message has no `Signed-off-by: Name <email>` line, or the licence is not one the lens database accepts |

Errors stop a submission; warnings are for the human who reviews it. Passing the check does not
mean the data is accepted: a reviewer decides, and a record enters `data/lenses` only after the
usual validation (`python -I tools/db/validate_lens_db.py`).

## What is not checked

- That the lens was really the one named. The check cannot see your lens.
- That the calibration target was flat and the images sharp. The residual is a symptom, not a proof.
- Whether the licence statement is true. That is your certification, under the sign-off.
