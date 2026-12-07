# Sensor and filmback records

YAML files validated against `docs/schema/sensor.v0.schema.json` by
`python -I tools/db/validate_db.py`. Each record is one camera body (or one camera of a phone): the
sensor's active area, photosite pitch, photosite count, shutter type and readout time, and a list
of recording modes, each with the filmback it uses and its de-squeeze factor.

## Rules for records

- Only figures the manufacturer has published. Every record lists at least one `https://` source.
- Anything derived or guessed (for example an active area computed from pitch times photosites) is
  listed by dotted path in `estimated_fields`. The software then carries it as `estimated`.
- Facts only: no text, tables or layouts copied from a third-party compilation. A dataset imported
  wholesale must have a permissive licence and an entry in `THIRD_PARTY_NOTICES.md`. None has been
  imported so far.
- `schema_version` is `MAJOR.MINOR`. A reader accepts any minor of the major it knows.

## Files and what is still missing

One file per maker (`arri.yaml`, `red.yaml`, `sony.yaml`, `blackmagic.yaml`, `vision-research.yaml`,
`panasonic.yaml`, `canon.yaml`, `nikon.yaml`, `dji.yaml`, `leica.yaml`, `olympus.yaml`, `aja.yaml`, `apertus.yaml`,
`digital-bolex.yaml`, `panavision.yaml`, `silicon-imaging.yaml`, `phones.yaml`, `phones-apple.yaml`,
`phones-samsung.yaml`). The stills, drone and older cinema bodies give the sensor size the maker publishes for each
mode; makers seldom state the photosite count or the shutter, so those are marked estimated. Cameras searched for but not yet found in a maker's own publications, with
where to look, are listed in `docs/data/sensor-todo.csv`; a record is added here only from the maker's own
figures, never from a third-party compilation.

Phones: makers publish megapixels, pixel size and 35 mm equivalents, almost never the sensor's size, so phone areas
are pixels times pitch and marked estimated. Apple states a pixel size only for some main cameras (12 Pro Max, 13 Pro,
14 Pro); other iPhones and lenses are not listed. For a real phone clip, File > Read Camera from Original Clip reads the
camera's own focal length and 35 mm equivalent, which gives the size of the recorded picture, crop included.

Film gates have no photosites, so they are not records here: the app lists them itself (`src/app/sensor_catalog.cpp`,
Kodak's published capture areas). Still to source from a film or camera maker: Academy 35 mm, 35 mm anamorphic (Scope)
camera aperture, standard 16 mm and Regular 8 (ARRI or Panavision film camera manuals give the ground-glass formats).

Every camera here and the maker's pages its figures came from are listed in `docs/data/camera-sources.md` (and
`.csv`), made from these files by `python -I tools/db/list_sources.py`: run it again after adding records.

## Importing an outside camera table

`python -I tools/db/import_camera_table.py table.csv --licence <SPDX> --source https://... --out <file>.yaml` turns
an outside camera database's CSV into records for your own records folder (shown in the app's database browser).
The licence must be permissive: non-commercial, no-derivatives, research-only and unknown licences are refused before
anything is written. Every imported figure is marked estimated, and each record names the table and its licence. Such
records stay in your own folder: a dataset added to `data/sensors` also needs a notice entry, as above.

## A custom filmback is always allowed

The database is a convenience, never a gate. A body or mode that is missing here does not block a
solve: the user can type any filmback, and without one the solver estimates it. A filmback the user
typed is carried as `user`; one found here is `known` unless the record marks it estimated.
