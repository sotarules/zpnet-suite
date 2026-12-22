"""Retained AUTO evidence for NOR14-QFI target studies and discovery backfill."""
from collections import deque
import copy
from itertools import chain, islice
import json
from statistics import fmean
from typing import NamedTuple

from zpnet.processes.photons import nor14_calibration as cal, nor14_offsets as offsets


class Sample(NamedTuple):
    detail: int
    sequence: int
    session: str
    segment: int
    q: float | None
    rise_ns: float
    fall_ns: float
    high1_mv: float

    def follows(self, previous):
        return (previous is not None and self.session == previous.session
                and self.segment == previous.segment and self.sequence == previous.sequence + 1)


def archived(db, model):
    """Stream the current reference epoch from one repeatable read snapshot."""
    profile = model.get("profile", cal.DEFAULT_PROFILE)
    key = cal.profile_key(profile)
    ref = model["reference"]
    if not ref or model["schema"] != cal.POOLED_SCHEMA:
        raise ValueError("Need a pooled NOR14-QFI reference.")
    # Revision zero may never have been saved. A reset creates an empty
    # reference, and a directional-to-pooled migration carries it forward.
    source = db.execute("""
        SELECT source_detail_id FROM photons_nor14_calibration
        WHERE profile=%s AND revision<=%s AND source_detail_id>0
          AND model->'reference'=%s::jsonb AND model->'settings'=%s::jsonb
          AND revision > COALESCE((
            SELECT max(revision) FROM photons_nor14_calibration
            WHERE profile=%s AND revision<=%s AND model->>'reference' IS NULL
          ),0)
        ORDER BY revision LIMIT 1""", (key, model["revision"],
        json.dumps(ref), json.dumps(model["settings"]), key, model["revision"])).fetchone()
    if not source:
        raise ValueError("No original reference detail found.")
    end = source[0]
    start = db.execute("""
        SELECT id FROM campaign_detail WHERE campaign_type='LANTERN' AND id<=%s
        ORDER BY id DESC OFFSET %s LIMIT 1""", (end, cal.SECONDS - 1)).fetchone()
    if not start:
        raise ValueError("Original reference minute missing from campaign_detail.")

    # Keep null q seconds for HIGH1 and block alignment. A FIXED prediction
    # still has measured edge times. Never infer an edge from the output LAP.
    with db.cursor(name="nor14_archive") as cur:
        cur.itersize = 256
        cur.execute("""
            SELECT d.id,d.sequence,c->>'session',(c->>'segment')::bigint,
                   (c->>'q')::float8,(a->>'rise_ns')::float8,(a->>'fall_ns')::float8,
                   (c#>>'{high1,high1_mv}')::float8
            FROM campaign_detail d
            CROSS JOIN LATERAL jsonb_to_record(d.payload)
                AS x(nor14_calibration jsonb,nor14_alpha jsonb,nor12r jsonb)
            CROSS JOIN LATERAL (SELECT x.nor14_calibration, x.nor14_alpha) AS z(c,a)
            WHERE d.id >= %s AND d.campaign_type='LANTERN' AND d.viable
              AND d.campaign IS NULL AND c->>'profile' IN (%s,%s) AND c->>'mode'='AUTO'
              AND c#>>'{gate,reason}'='LEARNING' AND a->>'status'='OK'
              AND c->>'session' IS NOT NULL AND c->>'segment' IS NOT NULL
              AND x.nor12r->>'raw_ns' IS NOT NULL AND c#>>'{high1,high1_mv}' IS NOT NULL
            ORDER BY d.id""", (start[0], profile, key))
        rows = (Sample(*row) for row in cur)
        head = list(islice(rows, 2 * cal.SECONDS))
        minute = head[:cal.SECONDS]
        if (len(head) != 2 * cal.SECONDS or minute[-1][:2] != (end, ref["sequence"])
                or any(not b.follows(a) for a, b in zip(head, head[1:]))):
            raise ValueError("Missing reference minute or its 60 s holdback.")
        for field in ("q", "rise_ns", "fall_ns", "high1_mv"):
            values = [getattr(s, field) for s in minute]
            if None in values or abs(fmean(values) - ref[field]) > 1e-6:
                raise ValueError(f"Archived {field} does not reproduce the reference.")
        yield from chain(head, rows)


def preview(database, model, token):
    """Run only live 10 s discovery on a private model, never precision fitting."""
    with database() as db:
        db.execute("SET TRANSACTION ISOLATION LEVEL REPEATABLE READ, READ ONLY")
        return replay(archived(db, model), model, token)


def preview_offsets(database, model, token, session, shadow):
    with database() as db:
        db.execute("SET TRANSACTION ISOLATION LEVEL REPEATABLE READ, READ ONLY")
        rows = (s for s in archived(db, model) if s.session != session)
        return replay(rows, model, token, shadow=shadow)


def replay(rows, model, token, *, shadow=None):
    draft = copy.deepcopy(model)
    pending = deque()
    evidence = offsets.empty()
    first = previous = None
    seconds = runs = slices = 0
    for s in rows:
        if not seconds:
            first = s.detail
        if not s.follows(previous):
            pending.clear()
            discovery = cal.Discovery()
            runs += 1
        seconds += 1
        previous = s
        pending.append(s)
        if len(pending) == cal.DISCOVERY_SECONDS + cal.SECONDS:
            cut = [pending.popleft() for _ in range(cal.DISCOVERY_SECONDS)]
            # Match Run.collect's tuple. Discovery reads only q, R, F and HIGH1.
            batch = [(v.q, v.rise_ns, v.fall_ns, None, None, None, v.high1_mv, None) for v in cut]
            if shadow is None:
                discovery.observe(draft, (s.segment, cut[-1].sequence), batch)
            else:
                offsets.accumulate(evidence, model, batch, cal.Q.scale)
            slices += 1
    if not slices and not (shadow and shadow["seconds"]):
        raise ValueError("No released NOR14 discovery slices.")
    result = dict(state="PREVIEW", token=token, profile=model.get("profile", cal.DEFAULT_PROFILE),
                  revision=model["revision"], result_revision=None,
                  target_ns=model["reference"]["lap_ns"], seconds=seconds, runs=runs,
                  slices=slices, first_detail_id=first, last_detail_id=previous.detail if previous else None)
    if shadow is not None:
        result.update(kind="OFFSETS", history=evidence)
        install_offsets(draft, result, shadow)
        return result
    for axis in ("q", "high1"):
        old, new = (model, draft) if axis == "q" else (model[axis], draft[axis])
        result[axis] = {k: v for k, v in new.get("provisional", {}).items()
                        if k not in old.get("provisional", {})}
    return result


def install_offsets(model, result, shadow):
    model["b_evidence"] = offsets.combine(result["history"], shadow)
    offsets.refresh(model, cal.MAX_MISSING)
    result.update(released=model["b_evidence"]["seconds"], live=shadow["seconds"],
                  q=model["offsets_ns"], high1=model["high1"]["offsets_ns"])


def merge(current, plan, shadow=None):
    """Preserve anything learned live since the preview, even a new provisional."""
    model = copy.deepcopy(current)
    receipt = dict(plan, preview_revision=plan["revision"], revision=current["revision"])
    if plan.get("kind") == "OFFSETS":
        install_offsets(model, receipt, shadow)
        del receipt["history"]
        model["revision"] += 1
        receipt.update(state="SAVED", result_revision=model["revision"])
        return model, receipt
    for axis, part in (("q", model), ("high1", model["high1"])):
        added = {k: v for k, v in plan[axis].items()
                 if k not in part["curves"][cal.POOLED] and k not in part.get("provisional", {})}
        receipt[axis] = added
        if added:
            part.setdefault("provisional", {}).update(added)
    if receipt["q"] or receipt["high1"]:
        model["revision"] += 1
        if "b_evidence" in model:
            offsets.refresh(model, cal.MAX_MISSING)
        receipt["state"] = "SAVED"
    else:
        receipt["state"] = "UNCHANGED"
    receipt["result_revision"] = model["revision"]
    return model, receipt
