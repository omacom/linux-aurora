# SPDX-License-Identifier: GPL-2.0-only
"""The xART guard's first-setup window spans provisioning and activation.

Under xart_guard_pins on a cold-boot Mac, the install's first Touch ID setup
gets a window that pins the SEP-xART lockers it rewrites (KUnit:
apple_sep_xart_guard). On a MacBook Air M1 (J313) the enclave rewrites them
at COPY_KEYBAG, after the create, and during the first activation, after its
LOAD_KEYBAG. So the window opens before the create, is recorded in the list
before the unfinished-create intent counts the list, is handed to the first
activation once the keybag is provisioned, and is shut by every exit before
that.
"""
from pathlib import Path
import re
import unittest

APPLE = Path(__file__).resolve().parents[3] / "drivers/soc/apple"


def function(text, name):
    """The source of `fn name`, from its signature to its closing brace."""
    match = re.search(rf"\bfn {name}\b", text)
    if match is None:
        raise AssertionError(f"fn {name} not found")
    opening = text.index("{", match.end())
    depth, end = 1, opening + 1
    while depth:
        depth += (text[end] == "{") - (text[end] == "}")
        end += 1
    return text[match.start():end]


class FirstSetupWindowTest(unittest.TestCase):
    def setUp(self):
        self.sks = (APPLE / "sks.rs").read_text()
        self.sbio = (APPLE / "sbio.rs").read_text()
        self.provision = function(self.sks, "sks_provision_identity_keybag")
        self.activate = function(self.sbio, "activate_touchid")

    def test_provisioning_opens_the_window_before_the_intent_and_the_create(self):
        steps = [
            "self.sks_req_create_identity_keybag(",
            "store.open_first_setup()",
            "SetupWindow {",
            "store.guard_listed_now()",
            "KeybagCreateIntent::new(",
            "intent.sending()",
            "crate::xart_guard::KeybagSetupWindow::open()",
            "self.sks_req_copy_keybag(handle)",
            "pin_window.end_copy()",
            "let committed =",
            "if let Err(e) = committed",
            "self.sks_req_unload_keybag(handle)",
            "pin_window.provisioned(",
            '"sks: identity keybag provisioned\\n"',
        ]
        places = [self.provision.find(step) for step in steps]
        self.assertNotIn(-1, places, steps)
        self.assertEqual(places, sorted(places), steps)
        for step in steps:
            self.assertEqual(self.provision.count(step), 1, step)
        # Only the drop guard shuts it during provisioning.
        self.assertNotIn("close_first_setup", self.provision)
        # Nothing else opens it.
        self.assertEqual(
            sum((APPLE / f).read_text().count("store.open_first_setup()")
                for f in ("sks.rs", "sbio.rs", "sep.rs", "refkey.rs")), 1)
        # Keybag intent syncs its parent directory before CREATE_KEYBAG is sent.
        keybag = (APPLE / "keybag.rs").read_text()
        record = function(keybag, "write_record")
        syncs = [
            "file.write_all(0, &head)?",
            "file.sync()?",
            "if state == STATE_INTENT",
            "file.sync_parent()?",
        ]
        self.assertEqual([record.index(s) for s in syncs], sorted(record.index(s) for s in syncs))

    def test_the_holder_shuts_the_window_on_drop(self):
        holder = self.sks[self.sks.index("impl Drop for SetupWindow"):]
        holder = function(holder, "drop")
        self.assertIn("if self.open", holder)
        self.assertIn("store.close_first_setup()", holder)
        provisioned = function(self.sks, "provisioned")
        self.assertLess(
            provisioned.index("store.commit_keybag(uuid, arm_activation)"),
            provisioned.index("diag::xart_guard_keybag_committed()"),
        )
        self.assertIn("self.open = false", provisioned)

    def test_post_reset_provision_updates_same_boot_matching_to_legacy(self):
        provisioned = function(self.sks, "provisioned")
        self.assertIn("else if", provisioned)
        else_branch = provisioned[provisioned.index("else if"):]
        self.assertIn("store.post_provision_matching(uuid)", else_branch)
        self.assertIn("Matching::Legacy", else_branch)
        self.assertIn("diag::xart_guard_keybag_legacy()", else_branch)

    def test_the_first_activation_holds_the_window_to_its_return(self):
        steps = [
            "let _window = crate::sks::SetupWindow::for_activation(self);",
            "store::Store::open()",
            "keybag::read(keybag::Slot::Identity)",
            "store.begin_activation(stored.uuid())",
            "self.sks_recover(&stored)",
        ]
        places = [self.activate.find(step) for step in steps]
        self.assertNotIn(-1, places, steps)
        self.assertEqual(places, sorted(places), steps)
        # After the early returns of a started or failed activation.
        self.assertLess(self.activate.find("self.touchid_failed.load(Relaxed)"), places[0])
        self.assertNotIn("drop(_window)", self.activate)
        self.assertNotIn("close_first_setup", self.activate)

    def test_no_activation_after_absent_sensor_or_failed_registration_keeps_it_open(self):
        bringup = function(self.sbio, "finish_keystore_bringup")
        absent = bringup[bringup.index("if dt::no_biometric_sensor()"):]
        absent = absent[:absent.index("} else if let Err(e) = self.register_bio()")]
        self.assertIn("store.close_first_setup()", absent)
        failed = bringup[bringup.index("if let Err(e) = self.register_bio()"):]
        failed = failed[:failed.index("\n        }\n") + 10]
        self.assertIn("store.close_first_setup()", failed)


if __name__ == "__main__":
    unittest.main()
