#!/usr/bin/env python3
# Copyright 2026 Jeff Long
# SPDX-License-Identifier: MIT
"""Check radio descriptions as a block publishes them: each file parses as YAML and keeps the static form in its
fields, its domains and its texts, every key has the shared table's labels, no label is repeated, a key the table
describes carries the table's description, and no description is only the label's words and a verb that restates it.
The label rules are those of the checker the form was tested with; its comparison against simulated blocks has no
counterpart here, where the block's own cases compare the description with its check. usage: check.py <labels.yaml>
<document.yaml>..., or check.py --self-test <labels.yaml> to run the checker on documents it must refuse."""
import math
import re
import sys

import yaml

SNAP = {None, "nearest", "below"}
SENTENCE = re.compile(r"^[A-Z0-9`(\"].*[.]$", re.S)


def pair_of(labels, part, key):
    """The [display, short] pair the table gives a key, or None for a key it lacks."""
    row = labels[part].get(key)
    return None if row is None else list(row[:2])


def shared_description(labels, part, key):
    """The description the table gives a key several families share, or None."""
    row = labels[part].get(key)
    return row[2] if row is not None and len(row) > 2 else None


# The words a description may not be made of alone, beside the label's: the verbs that only restate it.
RESTATING = {"sets", "selects", "enables", "the", "a", "an"}


def restates(description, display):
    """Whether a description is made only of the label's words and a verb that restates it."""
    words = re.findall(r"[a-z0-9]+", description.lower())
    return bool(words) and set(words) <= RESTATING | set(re.findall(r"[a-z0-9]+", display.lower()))


def problems(doc, labels):
    if not isinstance(doc, dict):
        return ["the document is not a map"]
    return static_problems(doc, labels)


# The static form: what a description holds and how its parts read.
STATIC_TOP = {"direction", "title", "common", "channel"}
# A flag or a text is the type of the setting's member and writes no domain; a stage map writes its entries alone.
DOMAINS = ("ranges", "choices", "absent")
SETTING_FIELDS = set(DOMAINS) | {"display", "short", "step", "multiple", "entries", "cases", "shared", "change", "unit", "attenuation", "snap",
                                 "affects", "disabled", "caution", "default", "description", "details"}
# The fields of a domain where it stands alone: in a case beside its if, and in a stage of entries beside its snap and
# its own description.
DOMAIN_FIELDS = set(DOMAINS) | {"step", "multiple", "entries"}
CASE_FIELDS = DOMAIN_FIELDS | {"if"}
STAGE_FIELDS = (DOMAIN_FIELDS - {"entries"}) | {"snap", "description"}
DISABLED_FIELDS = {"if", "description"}
CHANGE = {None, "stopped_only", "running_only", "next_start"}
# A sensor says what its value is, never how to show it: its type, a choice's words, a number's unit and resolution.
SENSOR_FIELDS = {"display", "short", "type", "choices", "unit", "resolution", "description", "details"}
SENSOR_TYPES = {"number", "integer", "text", "flag", "choice"}
# A reading the unit did not state is marked in the value: NaN for a number, the word unread for a two-state sensor a
# unit may lack, which is a choice of its two words and unread, and an empty text. A choice that lists unread says
# what it means in its details.
UNREAD = "unread"
# The numbers that state no unit, by key: a state number and a word of flags a device defines, which count nothing
# and measure nothing. Every other number states its unit.
BARE_NUMBERS = {"gps_servo_state", "gps_servo_health"}


def typed(where, r, key=None):
    """The problems of a sensor's type: one of SENSOR_TYPES, choices on a choice alone, unit and resolution on a number,
    and no unit on a number of BARE_NUMBERS."""
    out = []
    kind = r.get("type")
    if not isinstance(kind, str) or kind not in SENSOR_TYPES:
        return [f"{where}: type {kind!r} is none of {sorted(SENSOR_TYPES)}"]
    choices = r.get("choices")
    if kind == "choice" and not (isinstance(choices, list) and choices and all(isinstance(c, str) for c in choices)):
        out.append(f"{where}: a choice lists no words")
    if kind == "choice" and isinstance(choices, list) and UNREAD in choices and UNREAD not in str(r.get("details", "")):
        out.append(f"{where}: a choice lists {UNREAD} and its details do not say what it means")
    if kind != "choice" and "choices" in r:
        out.append(f"{where}: choices beside type {kind}")
    resolution = r.get("resolution")
    if kind == "number":
        if key in BARE_NUMBERS and r.get("unit"):
            out.append(f"{where}: a number that has no unit states one")
        if key not in BARE_NUMBERS and not r.get("unit"):
            out.append(f"{where}: a number states no unit")
        if isinstance(resolution, bool) or not isinstance(resolution, (int, float)) or not math.isfinite(resolution) or resolution <= 0:
            out.append(f"{where}: a number states no resolution above zero")
    elif "resolution" in r:
        out.append(f"{where}: resolution beside type {kind}")
    return out
OPS = {"in", "not", "not_in", "below", "upto", "above", "from"}


def static_problems(doc, labels):
    """The problems of a description in the static form, against the shared table of labels."""
    out = []
    out += [f"top-level field {f} is not of the form" for f in doc if f not in STATIC_TOP]
    if doc.get("direction") not in ("in", "out"):
        out.append("direction is neither in nor out")
    common = doc.get("common") or {}
    channel = doc.get("channel") or {}
    if not isinstance(common, dict) or not isinstance(channel, dict):
        return out + ["common or channel is not a map"]
    # A sensor stands under sensors at the level it applies to: inside common or inside a channel.
    common = dict(common)
    readings = common.pop("sensors", None) or {}
    if not isinstance(readings, dict):
        return out + ["common.sensors is not a map"]
    readings = dict(readings)
    whole = set(readings)
    settings = dict(common)
    first = None
    for name, group in channel.items():
        if not isinstance(group, dict):
            out.append(f"channel {name!r} is not a map")
            continue
        group = dict(group)
        own = group.pop("sensors", None) or {}
        if not isinstance(own, dict):
            out.append(f"channel {name!r}: sensors is not a map")
            own = {}
        for key in group:
            if key in common:
                out.append(f"channel {name!r}: {key} is under common too")
            settings.setdefault(key, group[key])
        for key in own:
            if key in whole:
                out.append(f"channel {name!r}: sensor {key} is under common too")
            readings.setdefault(key, own[key])
        if first is None:
            first = (set(group), set(own))
        elif (set(group), set(own)) != first:
            out.append(f"channel {name!r} holds other settings or sensors than the first channel")
    names = set(settings) | set(readings)

    def text(where, t, sentence=True):
        if not isinstance(t, str) or not t:
            out.append(f"{where}: no text")
            return
        if ";" in t:
            out.append(f"{where}: a semicolon joins two clauses")
        if sentence and not SENTENCE.match(t):
            out.append(f"{where}: not a complete sentence: {t!r}")
        for key in re.findall(r"`([^`]*)`", t):
            if key not in names:
                out.append(f"{where}: `{key}` names nothing of the document")

    def tests(where, cond):
        if not isinstance(cond, dict) or not cond:
            out.append(f"{where}: an if that is no map of tests")
            return
        for key, test in cond.items():
            if key not in names:
                out.append(f"{where}: tests {key}, which is no setting or sensor")
            if isinstance(test, dict) and not set(test) <= OPS:
                out.append(f"{where}: {key} has a test of no known kind")

    def labeled(where, e, part, key):
        pair = pair_of(labels, part, key)
        if pair is not None and [e.get("display"), e.get("short")] != pair:
            out.append(f"{where}: labeled {e.get('display')!r}, {e.get('short')!r}, the table says {pair}")
        shared = shared_description(labels, part, key)
        if shared is not None and e.get("description") != shared:
            out.append(f"{where}: described {e.get('description')!r}, the table says {shared!r}")
        if isinstance(e.get("description"), str) and pair is not None and restates(e["description"], pair[0]):
            out.append(f"{where}.description: restates the label {pair[0]!r}")

    def bound(b):
        return b is None or (isinstance(b, (int, float)) and not isinstance(b, bool))

    def domain(where, d, needed=False):
        for f in ("range", "flag", "text"):
            if f in d:
                out.append(f"{where}: field {f} is not of the form")
        kinds = [k for k in DOMAINS if k in d]
        if len(kinds) > 1 or (needed and not kinds):
            out.append(f"{where}: {len(kinds)} domains, where {'one is' if needed else 'one or none is'} the form")
            return
        if "step" in d and kinds != ["ranges"]:
            out.append(f"{where}: a step beside no ranges")
        k = kinds[0] if kinds else None
        v = d.get(k)
        if k == "ranges":
            if not (isinstance(v, list) and v and all(isinstance(r, list) and len(r) == 2 and bound(r[0]) and bound(r[1]) for r in v)):
                out.append(f"{where}: ranges that are no [[lo, hi], ...]")
            elif any(None not in r and r[0] > r[1] for r in v):
                out.append(f"{where}: lo above hi")
            elif "step" in d and (len(v) != 1 or v[0][0] is None):
                out.append(f"{where}: a step beside other than one range with a lo")
        elif k == "choices":
            if not (isinstance(v, list) and v):
                out.append(f"{where}: choices with no values")
            if "multiple" in d and d["multiple"] is not True:
                out.append(f"{where}: multiple is {d['multiple']!r}, and only true is written")
        elif k == "absent":
            text(f"{where}.absent", v)
        if "entries" in d and k is not None:
            out.append(f"{where}: entries beside a domain")
        for e, ed in (d.get("entries") or {}).items():
            if not isinstance(ed, dict):
                out.append(f"{where}.entries.{e}: no domain")
            else:
                out.extend(f"{where}.entries.{e}: field {f} is not of the form" for f in ed if f not in STAGE_FIELDS)
                if "description" in ed:
                    text(f"{where}.entries.{e}.description", ed["description"])
                domain(f"{where}.entries.{e}", ed, needed=True)
        if d.get("snap") not in SNAP:
            out.append(f"{where}: snap {d.get('snap')!r}")

    for key, e in settings.items():
        where = f"settings.{key}"
        if key not in labels["settings"]:
            out.append(f"{where}: the key is not in the table of labels")
        if not isinstance(e, dict):
            out.append(f"{where}: not a map")
            continue
        out += [f"{where}: field {f} is not of the form" for f in e if f not in SETTING_FIELDS]
        labeled(where, e, "settings", key)
        if "cases" in e:
            cases = e["cases"]
            if not isinstance(cases, list) or not cases or any(k in e for k in DOMAINS):
                out.append(f"{where}: cases that are no list, or a domain beside them")
                cases = cases if isinstance(cases, list) else []
            for i, c in enumerate(cases):
                if not isinstance(c, dict):
                    out.append(f"{where}.cases[{i}]: not a map")
                    continue
                out.extend(f"{where}.cases[{i}]: field {f} is not of the form" for f in c if f not in CASE_FIELDS)
                if "if" in c:
                    tests(f"{where}.cases[{i}].if", c["if"])
                elif i != len(cases) - 1:
                    out.append(f"{where}.cases[{i}]: a case with no test before the last")
                domain(f"{where}.cases[{i}]", {f: v for f, v in c.items() if f != "if"}, needed=True)
        else:
            domain(where, e)
        if "shared" in e and e["shared"] is not True:
            out.append(f"{where}: shared is {e['shared']!r}, and only true is written")
        if e.get("change") not in CHANGE:
            out.append(f"{where}: change {e.get('change')!r}")
        if "attenuation" in e and e["attenuation"] is not True:
            out.append(f"{where}: attenuation is {e['attenuation']!r}, and only true is written")
        for m in e.get("affects", []):
            if m not in names:
                out.append(f"{where}: affects {m}, which the document does not name")
        for i, c in enumerate(e.get("disabled", [])):
            if not isinstance(c, dict):
                out.append(f"{where}.disabled[{i}]: not a map")
                continue
            out.extend(f"{where}.disabled[{i}]: field {f} is not of the form" for f in c if f not in DISABLED_FIELDS)
            tests(f"{where}.disabled[{i}].if", c.get("if"))
            text(f"{where}.disabled[{i}].description", c.get("description"))
        desc = e.get("description")
        text(f"{where}.description", desc)
        if isinstance(desc, str) and not re.match(r"^[A-Z][a-z]+s ", desc):
            out.append(f"{where}.description: does not begin with its verb")
        for f in ("details", "caution"):
            if f in e:
                text(f"{where}.{f}", e[f])
    for key, r in readings.items():
        where = f"sensors.{key}"
        if key not in labels["sensors"]:
            out.append(f"{where}: the key is not in the table of labels")
        if not isinstance(r, dict):
            out.append(f"{where}: not a map")
            continue
        out += [f"{where}: field {f} is not of the form" for f in r if f not in SENSOR_FIELDS]
        out += typed(where, r, key)
        labeled(where, r, "sensors", key)
        text(f"{where}.description", r.get("description"))
        if isinstance(r.get("description"), str) and not re.match(r"^[A-Z][a-z]+s ", r["description"]):
            out.append(f"{where}.description: does not begin with its verb")
        if "details" in r:
            text(f"{where}.details", r["details"])
    return out


def self_test(labels):
    """Each document the form forbids gives its problem, and each one it allows gives none."""
    tried = []
    state = shared_description(labels, "sensors", "stream_state")
    sensors = {"stream_state": {"display": "Stream state", "short": "STATE", "type": "choice", "choices": ["stopped", "streaming"], "description": state}}
    temp = {"display": "Board temperature", "short": "TEMP", "type": "number", "unit": "C", "resolution": 1, "description": "Tells the board's temperature."}
    servo = {"display": "Servo state", "short": "SERVO ST", "type": "number", "resolution": 1, "description": "Reports the state number of the GPSDO servo."}
    rate = {"display": "Sample rate", "short": "RATE"}
    rated = shared_description(labels, "settings", "sample_rate")
    tuned = shared_description(labels, "settings", "frequency")
    powered = shared_description(labels, "settings", "bias_tee")
    still = {"direction": "in", "common": {"sample_rate": dict(rate, ranges=[[1, 2]], description=rated), "sensors": sensors}}
    tried += [
        (still, None),
        (dict(still, direction="out"), None),
        (dict(still, direction="out", caution="Radiates at the frequency set."), "top-level field caution is not of the form"),
        (dict(still, format="radio 2"), "top-level field format is not of the form"),
        (dict(still, direction="receive"), "direction is neither in nor out"),
        (dict(still, state={"running": {"now": False}}), "top-level field state is not of the form"),
        (dict(still, readings=sensors), "top-level field readings is not of the form"),
        (dict(still, channel={"A": {"frequency": {"display": "Frequency", "short": "FREQ", "ranges": [[1, 2]], "description": tuned},
                                    "sensors": {"lo_locked": {"display": "LO lock", "short": "LO LOCK", "type": "flag", "description": "Tells whether the LO locked."}}}}), None),
        (dict(still, channel={"A": {"sensors": {"lo_locked": {"good": True, "type": "flag", "description": "Reports the lock of the LO."}}}}),
         "sensors.lo_locked: field good is not of the form"),
        (dict(still, common={"sensors": dict(sensors, temp=temp)}), None),
        (dict(still, common={"sensors": {"temp": {k: v for k, v in temp.items() if k != "type"}}}), "sensors.temp: type None is none of ['choice', 'flag', 'integer', 'number', 'text']"),
        (dict(still, common={"sensors": {"temp": dict(temp, type="float")}}), "sensors.temp: type 'float' is none of ['choice', 'flag', 'integer', 'number', 'text']"),
        (dict(still, common={"sensors": {"temp": {k: v for k, v in temp.items() if k != "unit"}}}), "sensors.temp: a number states no unit"),
        (dict(still, common={"sensors": dict(sensors, gps_servo_state=servo)}), None),
        (dict(still, common={"sensors": {"gps_servo_state": dict(servo, unit="state")}}), "sensors.gps_servo_state: a number that has no unit states one"),
        (dict(still, common={"sensors": {"temp": {k: v for k, v in temp.items() if k != "resolution"}}}), "sensors.temp: a number states no resolution above zero"),
        (dict(still, common={"sensors": {"temp": dict(temp, resolution=0)}}), "sensors.temp: a number states no resolution above zero"),
        (dict(still, common={"sensors": {"temp": dict(temp, type=["number"])}}), "sensors.temp: type ['number'] is none of ['choice', 'flag', 'integer', 'number', 'text']"),
        (dict(still, common={"sensors": {"temp": dict(temp, type={"number": 1})}}), "sensors.temp: type {'number': 1} is none of ['choice', 'flag', 'integer', 'number', 'text']"),
        (dict(still, common={"sensors": {"temp": dict(temp, resolution=float("nan"))}}), "sensors.temp: a number states no resolution above zero"),
        (dict(still, common={"sensors": {"temp": dict(temp, resolution=float("inf"))}}), "sensors.temp: a number states no resolution above zero"),
        (dict(still, common={"sensors": {"temp": dict(temp, type="integer")}}), "sensors.temp: resolution beside type integer"),
        (dict(still, common={"sensors": {"temp": dict(temp, digits=1)}}), "sensors.temp: field digits is not of the form"),
        (dict(still, common={"sensors": {"temp": dict(temp, format="%.1f")}}), "sensors.temp: field format is not of the form"),
        (dict(still, common={"sensors": {"stream_state": dict(sensors["stream_state"], choices=[])}}), "sensors.stream_state: a choice lists no words"),
        (dict(still, common={"sensors": {"stream_state": dict(sensors["stream_state"], type="text")}}), "sensors.stream_state: choices beside type text"),
        (dict(still, common={"sensors": {"stream_state": dict(sensors["stream_state"], choices=["stopped", "streaming", "unread"])}}),
         "sensors.stream_state: a choice lists unread and its details do not say what it means"),
        (dict(still, common={"sensors": {"stream_state": dict(sensors["stream_state"], choices=["stopped", "streaming", "unread"],
                                                                details="The word unread means the unit did not state the reading.")}}), None),
        (dict(still, common={"sample_rate": {"ranges": [[1, 2]], "choices": [1], "description": "Sets the sample rate."}}),
         "settings.sample_rate: 2 domains, where one or none is the form"),
        (dict(still, common={"sample_rate": {"range": [1, 2], "description": "Sets the sample rate."}}),
         "settings.sample_rate: field range is not of the form"),
        (dict(still, common={"bias_tee": {"flag": True, "description": "Enables DC on the antenna connector."}}),
         "settings.bias_tee: field flag is not of the form"),
        (dict(still, common={"bias_tee": {"display": "Bias tee", "short": "BIAS T", "description": powered}}), None),
        (dict(still, common={"bias_tee": {"display": "Antenna power", "short": "BIAS T", "description": "Powers an active antenna."}}),
         "settings.bias_tee: labeled 'Antenna power', 'BIAS T', the table says ['Bias tee', 'BIAS T']"),
        (dict(still, notes=["The output is scaled."]), "top-level field notes is not of the form"),
        (dict(still, common={"gains": {"ranges": [[None, 2]], "step": 1, "description": "Sets the gain."}}),
         "settings.gains: a step beside other than one range with a lo"),
        (dict(still, common={"frequency": {"cases": [{"if": {"opened": False}, "ranges": [[1, 2]]}, {"ranges": [[1, 3]]}],
                                           "description": "Sets the center frequency."}}),
         "settings.frequency.cases[0].if: tests opened, which is no setting or sensor"),
        (dict(still, common={"no_such_key": {"description": "Enables nothing."}}),
         "settings.no_such_key: the key is not in the table of labels"),
        (dict(still, common={"direct_sampling": {"display": "Direct sampling", "short": "DIRECT", "choices": ["off"], "description": "Enables direct sampling."}}),
         "settings.direct_sampling.description: restates the label 'Direct sampling'"),
        (dict(still, common={"direct_sampling": {"display": "Direct sampling", "short": "DIRECT", "choices": ["off"], "description": "Receives HF without the tuner."}}), None),
        (dict(still, common={"sample_rate": dict(rate, ranges=[[1, 2]], description="Sets the sample rate.")}),
         f"settings.sample_rate: described 'Sets the sample rate.', the table says {rated!r}"),
        (dict(still, common={"sample_rate": {"ranges": [[1, 2]], "value": 1, "description": "Sets the sample rate."}}),
         "settings.sample_rate: field value is not of the form"),
        (dict(still, common={"sample_rate": dict(rate, ranges=[[1, 2]], held="sample_rate", description=rated)}),
         "settings.sample_rate: field held is not of the form"),
        (dict(still, common={"frequency": {"cases": [{"if": {"sample_rate": 1}, "ranges": [[1, 2]], "outside": "nearest"}, {"ranges": [[1, 3]]}],
                                           "description": tuned}}),
         "settings.frequency.cases[0]: field outside is not of the form"),
        (dict(still, common={"bias_tee": {"display": "Bias tee", "short": "BIAS T", "description": powered,
                                          "disabled": [{"if": {"sample_rate": 1}, "description": "The value is held.", "moves": ["sample_rate"]}]}}),
         "settings.bias_tee.disabled[0]: field moves is not of the form"),
        (dict(still, common={"gain_elements": {"display": "Gain elements", "short": "GAIN ELEM", "entries": {"RF": {"choices": [0, 6], "unit": "dB"}},
                                               "description": shared_description(labels, "settings", "gain_elements")}}),
         "settings.gain_elements.entries.RF: field unit is not of the form"),
        (dict(still, common={"gain_elements": {"display": "Gain elements", "short": "GAIN ELEM", "entries": {"RF": {"choices": [0, 6], "snap": "below"}},
                                               "description": shared_description(labels, "settings", "gain_elements")}}), None),
        (dict(still, common={"gain_elements": {"display": "Gain elements", "short": "GAIN ELEM",
                                               "entries": {"RF": {"choices": [0, 6], "snap": "below", "description": "Amplifies ahead of the mixer."}},
                                               "description": shared_description(labels, "settings", "gain_elements")}}), None),
        (dict(still, common={"gain_elements": {"display": "Gain elements", "short": "GAIN ELEM", "entries": {"RF": {"choices": [0, 6], "description": "amplifies"}},
                                               "description": shared_description(labels, "settings", "gain_elements")}}),
         "settings.gain_elements.entries.RF.description: not a complete sentence: 'amplifies'"),
    ]
    bad = 0
    for doc, want in tried:
        found = problems(doc, labels)
        if (want is None and found) or (want is not None and want not in found):
            print(f"self-test: direction {doc.get('direction')!r}, top-level fields {sorted(doc)}: expected {want!r}, found {found}")
            bad += 1
    print(f"self-test: {len(tried)} documents, {bad} wrong")
    return 1 if bad else 0


def main(argv):
    if len(argv) == 2 and argv[0] == "--self-test":
        return self_test(yaml.safe_load(open(argv[1])))
    if len(argv) < 2:
        print(__doc__)
        return 2
    labels = yaml.safe_load(open(argv[0]))
    bad = 0
    for path in argv[1:]:
        doc = yaml.safe_load(open(path))
        found = problems(doc, labels)
        for p in found:
            print(f"{path}: {p}")
        bad += len(found)
        doc = doc if isinstance(doc, dict) else {}
        groups = [doc.get("common") or {}, next(iter((doc.get("channel") or {}).values()), {})]
        count = sum(len([k for k in g if k != "sensors"]) for g in groups)
        sensed = sum(len(g.get("sensors") or {}) for g in groups)
        print(f"{path}: {count} settings, {sensed} sensors, {len(found)} problems")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
