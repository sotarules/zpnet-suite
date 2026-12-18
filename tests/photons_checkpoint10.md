# PHOTONS recovery at one observation per second

Apply at the suite root on afc2e267. Deploy the PHOTONS Python files together
at a normal restart. No database schema change, manual conversion, firmware
flash or campaign reset is needed. The first write upgrades the existing
singleton automatically. Run only one PHOTONS writer.

## Acceptance

```sh
zt photons_checkpoint10_test
zt photons_high1_restore_test
zt photons_raw500_test
zt photons_nor14 --self-test
```

The first test needs the usual PostgreSQL connection and temporary table
privileges. It uses connection-local temporary tables with public excluded
from the search path. No hardware commands are sent. It compares reconstructed
state at each position and the next calculation after each simulated restart.
It also exercises minute seals, rollback and retry, campaign boundaries, gaps,
reset, restore proof, acknowledgement, corruption and format conversion.

After the patched process is running, use the read-only database witness.

```sh
zt photons_cadence_witness --db
```

Look for the checkpoint_sizes stage. PHOTONS_RECOVERY carries checkpoint_span
0 through 9. PHOTONS_RECOVERY_BASE stays fixed between full writes. The two
reported sizes describe the current stored values. They do not measure WAL
traffic or device writes.

## Recovery contract

* Each canonical observation still commits with its campaign update, any
  newly sealed minute detail and a complete reference to its restart state.
  The durability boundary remains the last successful database commit.
* At span 0 the base contains the literal state. For spans 1 through 9 the
  head includes a cumulative increment relative to that base. A history
  retains the exact matching suffix and supplies the new entries. Changed
  histories without such a match are replaced in full. All other values,
  including the open minute, missing slots and running statistics, are literal.
* Ten consecutive observations at 1 Hz set the full-write cadence. A stalled
  writer follows producer sequence and update count as it catches up. A gap,
  epoch change, campaign boundary or restore journal change forces a full write.
* Restart checks both documents, reconstructs the latest committed snapshot
  and uses the existing restore protocol and sealed minute records. Missing
  or mismatched bases raise an error. There is no replay of historical laps
  and no fallback to an older measurement.

## Returning to afc2e267

The old reader cannot decode the compact head. If reverting after an upgrade,
stop PHOTONS and keep it stopped. From the suite root, use the patched code
with the same Python environment and database settings as the service.

```sh
python3 - <<'PY'
from zpnet.processes.photons import checkpoint
from zpnet.shared.db import open_db

with open_db(row_dict=True) as conn:
    checkpoint.materialize_legacy(conn.cursor())
print("PHOTONS recovery is ready for the prior reader.")
PY
```

Only after the conversion succeeds, revert the code and restart PHOTONS.
The conversion locks the head and writes the reconstructed snapshot and
restore journal in the old format in a single transaction. It leaves all
observations and sealed minutes intact. It is safe to repeat while stopped.
