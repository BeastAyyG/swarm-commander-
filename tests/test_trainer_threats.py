#!/usr/bin/env python3
"""
test_trainer_threats.py — Unit tests for the threat-profile library
=====================================================================
"""

import copy
import json
import os
import sys
import tempfile
import unittest

_REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_SRC_DIR = os.path.join(_REPO_ROOT, "src")
if _SRC_DIR not in sys.path:
    sys.path.insert(0, _SRC_DIR)

from trainer.threats import (
    THREAT_PROFILES,
    BASE_PROFILES,
    get_profile,
    register_profile,
    list_profiles,
    load_threats,
    save_threats,
    profiles_for_base,
)


def _good_spec(name="Test Profile"):
    return {
        "name": name,
        "description": "a test profile",
        "base_profile": "ATTACK",
        "speed": 15.0,
        "altitude": 40.0,
        "rcs": 0.5,
        "loiter_s": 0.0,
        "count_hint": 3,
        "tags": ["test"],
    }


class TestBuiltins(unittest.TestCase):
    def test_at_least_eight_builtins(self):
        self.assertGreaterEqual(len(THREAT_PROFILES), 8)

    def test_all_builtins_validate(self):
        # every built-in must pass the public registration validator
        for name, spec in THREAT_PROFILES.items():
            try:
                register_profile(spec)
            except ValueError as exc:
                self.fail(f"built-in '{name}' failed validation: {exc}")

    def test_all_four_base_behaviors_covered(self):
        for base in BASE_PROFILES:
            self.assertGreater(
                len(profiles_for_base(base)), 0,
                f"no built-in profile uses base behavior {base}",
            )


class TestGetProfile(unittest.TestCase):
    def test_returns_copy_not_reference(self):
        spec = get_profile("FPV Kamikaze")
        spec["speed"] = 999.0
        spec["tags"].append("mutated")
        fresh = get_profile("FPV Kamikaze")
        self.assertNotEqual(fresh["speed"], 999.0)
        self.assertNotIn("mutated", fresh["tags"])

    def test_unknown_raises_keyerror(self):
        with self.assertRaises(KeyError):
            get_profile("No Such Threat")


class TestRegisterProfile(unittest.TestCase):
    def tearDown(self):
        THREAT_PROFILES.pop("Test Profile", None)

    def test_register_and_retrieve(self):
        register_profile(_good_spec())
        self.assertEqual(get_profile("Test Profile")["speed"], 15.0)

    def test_overwrites_existing_name(self):
        register_profile(_good_spec())
        spec2 = _good_spec()
        spec2["speed"] = 20.0
        register_profile(spec2)
        self.assertEqual(get_profile("Test Profile")["speed"], 20.0)

    def test_bad_base_profile_rejected(self):
        spec = _good_spec()
        spec["base_profile"] = "ORBITAL"
        with self.assertRaises(ValueError):
            register_profile(spec)

    def test_rcs_out_of_range_rejected(self):
        for bad_rcs in (-0.1, 1.5):
            spec = _good_spec()
            spec["rcs"] = bad_rcs
            with self.assertRaises(ValueError):
                register_profile(spec)

    def test_missing_field_rejected(self):
        spec = _good_spec()
        del spec["altitude"]
        with self.assertRaises(ValueError):
            register_profile(spec)

    def test_speed_out_of_range_rejected(self):
        spec = _good_spec()
        spec["speed"] = 100.0
        with self.assertRaises(ValueError):
            register_profile(spec)


class TestListAndFilter(unittest.TestCase):
    def test_sorted(self):
        names = list_profiles()
        self.assertEqual(names, sorted(names))

    def test_tag_filter(self):
        swarm = list_profiles(tag="swarm")
        self.assertIn("Swarm Raid Group", swarm)
        self.assertNotIn("ISR Quadcopter", swarm)

    def test_unknown_tag_empty(self):
        self.assertEqual(list_profiles(tag="no-such-tag"), [])


class TestPersistence(unittest.TestCase):
    def test_load_save_roundtrip(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "sub", "threats.json")
            save_threats(path)
            # wipe a built-in, reload, confirm it returns
            saved = copy.deepcopy(THREAT_PROFILES)
            THREAT_PROFILES.clear()
            try:
                count = load_threats(path)
                self.assertEqual(count, len(saved))
                self.assertEqual(set(THREAT_PROFILES), set(saved))
                self.assertEqual(
                    get_profile("FPV Kamikaze")["speed"],
                    saved["FPV Kamikaze"]["speed"],
                )
            finally:
                THREAT_PROFILES.clear()
                THREAT_PROFILES.update(saved)

    def test_load_registers_new_profile(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "extra.json")
            with open(path, "w", encoding="utf-8") as fh:
                json.dump({"profiles": [_good_spec("Loaded Threat")]}, fh)
            try:
                count = load_threats(path)
                self.assertEqual(count, 1)
                self.assertIn("Loaded Threat", list_profiles())
            finally:
                THREAT_PROFILES.pop("Loaded Threat", None)

    def test_load_bad_file_raises(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "bad.json")
            with open(path, "w", encoding="utf-8") as fh:
                json.dump({"nope": []}, fh)
            with self.assertRaises(ValueError):
                load_threats(path)

    def test_profiles_for_base_invalid_base(self):
        with self.assertRaises(ValueError):
            profiles_for_base("ORBITAL")


if __name__ == "__main__":
    unittest.main()
