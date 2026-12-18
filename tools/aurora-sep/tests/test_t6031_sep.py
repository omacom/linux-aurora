"""T6031/T6034 (MacBook Pro 14"/16" M3 Max) SEP and Mesa sensor device tree and profile.

Set DTC to this kernel's built scripts/dtc/dtc for Apple floating-point cells.
"""

from pathlib import Path
import os
import re
import shutil
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[3]
DTS = ROOT / "arch/arm64/boot/dts/apple"
DTC = os.environ.get("DTC", "dtc")
PROFILE = (ROOT / "drivers/soc/apple/profile.rs").read_text()

SEP_DART = "/soc/iommu@388ac0000"
SEP = "/soc/sep@38a400000"
MBOX = "/soc/mailbox@38a408000"
BUS = "/soc/spi@391108000"
CLKREF = "/clock-ref"
SENSOR = BUS + "/fingerprint@0"
PINCTRL_NUB = "/soc/pinctrl@2a01f0000"
PINCTRL_AP = "/soc/pinctrl@2b3000000"
# AIC2_IRQ cells: <type die irq flags>, IRQ_TYPE_LEVEL_HIGH = 4.
LEVEL_HIGH = 4
# GPIO interrupt cells: <pin flags>, IRQ_TYPE_EDGE_RISING = 1.
EDGE_RISING = 1


@unittest.skipUnless(all(shutil.which(tool) for tool in ("cpp", DTC, "fdtget")),
                     "requires cpp, dtc and fdtget")
class T6031SepTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(prefix="aurora-t6031-sep-")
        cls.addClassCleanup(cls.temp.cleanup)
        cls.out = Path(cls.temp.name)

    def compile_board(self, dts_stem):
        pp = subprocess.run(["cpp", "-nostdinc", "-undef", "-D__DTS__", "-x",
                             "assembler-with-cpp", "-I", str(ROOT / "include"),
                             "-I", str(DTS), str(DTS / f"{dts_stem}.dts")],
                            check=True, capture_output=True)
        output = self.out / f"{dts_stem}.dtb"
        subprocess.run([DTC, "-q", "-I", "dts", "-O", "dtb", "-o", str(output)],
                       input=pp.stdout, check=True, capture_output=True)
        return output

    def prop(self, dtb, node, name, kind="x"):
        return subprocess.run(["fdtget", "-t", kind, str(dtb), node, name],
                              check=True, capture_output=True, text=True).stdout.split()

    def props(self, dtb, node):
        return subprocess.run(["fdtget", "-p", str(dtb), node],
                              check=True, capture_output=True, text=True).stdout.split()

    def cells(self, dtb, node, name):
        return [int(cell, 16) for cell in self.prop(dtb, node, name)]

    def irqs(self, dtb, node):
        cells = self.cells(dtb, node, "interrupts")
        self.assertEqual(len(cells) % 4, 0)
        quads = [cells[i:i + 4] for i in range(0, len(cells), 4)]
        for kind, die, _, flags in quads:
            self.assertEqual((kind, die, flags), (0, 0, LEVEL_HIGH))
        return [irq for _, _, irq, _ in quads]

    def test_m3_max_boards_describe_sep_and_sensor(self):
        boards = [
            ("t6031-j514c", "apple/mesacal-j514c.bin", "disabled"),
            ("t6031-j516c", "apple/mesacal-j516c.bin", "okay"),
            ("t6034-j514m", "apple/mesacal-j514m.bin", "disabled"),
            ("t6034-j516m", "apple/mesacal-j516m.bin", "disabled"),
        ]
        for stem, fw, sep_status in boards:
            with self.subTest(board=stem):
                dtb = self.compile_board(stem)
                self.assertEqual(self.prop(dtb, SEP_DART, "status", "s"), [sep_status])
                self.assertEqual(self.prop(dtb, SEP, "status", "s"), [sep_status])
                self.assertEqual(self.prop(dtb, MBOX, "status", "s"), ["okay"])
                self.assertEqual(self.cells(dtb, SEP_DART, "apple,dma-range"),
                                 [0x100, 0x4000, 0, 0x3ff00000])
                self.assertEqual(self.cells(dtb, SEP_DART, "apple,dma-offset"), [0, 0])
                self.assertEqual(self.prop(dtb, "/aliases", "sep", "s"), [SEP])

                self.assertEqual(self.prop(dtb, BUS, "status", "s"), ["okay"])
                self.assertEqual(self.prop(dtb, SENSOR, "status", "s"), ["okay"])
                self.assertEqual(self.prop(dtb, SENSOR, "firmware-name", "s"), [fw])
                nub = int(self.prop(dtb, PINCTRL_NUB, "phandle")[0], 16)
                self.assertEqual(self.cells(dtb, SENSOR, "enable-gpios"), [nub, 53, 0])
                self.assertEqual(self.prop(dtb, SENSOR, "spi-max-frequency", "u"), ["8000000"])
                self.assertEqual(self.prop(dtb, SENSOR, "spi-cs-setup-delay-ns", "u"), ["20"])
                self.assertEqual(self.prop(dtb, SENSOR, "spi-cs-hold-delay-ns", "u"), ["20"])
                properties = self.props(dtb, SENSOR)
                self.assertIn("spi-cpha", properties)
                self.assertNotIn("spi-cpol", properties)
                ap = int(self.prop(dtb, PINCTRL_AP, "phandle")[0], 16)
                self.assertEqual(self.cells(dtb, SENSOR, "interrupt-parent"), [ap])
                self.assertEqual(self.cells(dtb, SENSOR, "interrupts"), [34, EDGE_RISING])
                self.assertNotIn("cs-gpios", self.props(dtb, BUS))
                clkref = int(self.prop(dtb, CLKREF, "phandle")[0], 16)
                self.assertEqual(self.prop(dtb, CLKREF, "clock-frequency", "u"), ["24000000"])
                self.assertEqual(self.cells(dtb, BUS, "clocks"), [clkref])

    def test_addresses_and_interrupts_match_the_adt(self):
        dtb = self.compile_board("t6031-j514c")
        self.assertEqual(self.cells(dtb, SEP_DART, "reg"), [0x3, 0x88ac0000, 0, 0x4000])
        self.assertEqual(self.irqs(dtb, SEP_DART), [579])
        self.assertEqual(self.cells(dtb, SEP, "reg")[:4], [0x3, 0x8a400000, 0, 0x6c000])
        self.assertEqual(self.cells(dtb, MBOX, "reg"), [0x3, 0x8a408000, 0, 0x4000])
        self.assertEqual(self.prop(dtb, MBOX, "interrupt-names", "s"),
                         ["send-empty", "send-not-empty", "recv-empty", "recv-not-empty"])
        self.assertEqual(self.irqs(dtb, MBOX), [573, 574, 575, 576])
        mbox = int(self.prop(dtb, MBOX, "phandle")[0], 16)
        dart = int(self.prop(dtb, SEP_DART, "phandle")[0], 16)
        self.assertEqual(self.cells(dtb, SEP, "mboxes"), [mbox])
        self.assertEqual(self.cells(dtb, SEP, "iommus"), [dart, 0])
        self.assertEqual(self.cells(dtb, BUS, "reg"), [0x3, 0x91108000, 0, 0x4000])
        self.assertEqual(self.irqs(dtb, BUS), [1313])
        self.assertEqual(self.cells(dtb, SENSOR, "reg"), [0])

    def test_profile_selected_by_soc(self):
        select = PROFILE.split("fn select(", 1)[1]
        line = next(line for line in select.splitlines() if 'b"apple,t6031"' in line)
        self.assertEqual(line.strip(), 'if has(b"apple,t6031") || has(b"apple,t6034") {')
        profile = re.search(r"const T6031: PlatformProfile = PlatformProfile \{(.*?)\n\};",
                            PROFILE, re.S).group(1)
        self.assertIn("..T8122", profile)
        self.assertIn("controller_base: 0x3_9110_8000", profile)


if __name__ == "__main__":
    unittest.main()
