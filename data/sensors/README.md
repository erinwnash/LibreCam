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

## A custom filmback is always allowed

The database is a convenience, never a gate. A body or mode that is missing here does not block a
solve: the user can type any filmback, and without one the solver estimates it. A filmback the user
typed is carried as `user`; one found here is `known` unless the record marks it estimated.
