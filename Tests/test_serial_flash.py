"""Offline tests only: no serial ports are opened."""
import importlib.util
from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock

spec = importlib.util.spec_from_file_location(
    'serial_flash', Path(__file__).resolve().parents[1]/'Tools/serial_flash.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class FlashTests(unittest.TestCase):
    def test_valid_current_image(self):
        data = module.check_image(module.ROOT/'build-mecanum-keyboard/C30D_mecanum_keyboard.bin')
        self.assertLess(len(data), module.SECTOR_SIZE)

    def test_backup_mismatch_never_erases(self):
        boot = Mock()
        boot.read_memory_data.side_effect = [b'a'*16384, b'b'*16384]
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaisesRegex(RuntimeError, 'Backup mismatch'):
                module.program(boot, b'new firmware', Path(folder)/'backup')
        boot.erase_memory.assert_not_called()
        boot.write_memory_data.assert_not_called()

    def test_backup_then_only_sector_zero_then_verify(self):
        boot = Mock()
        image = b'new firmware'
        boot.read_memory_data.side_effect = [b'a'*16384, b'a'*16384, image]
        with tempfile.TemporaryDirectory() as folder:
            dest = Path(folder)/'backup'
            module.program(boot, image, dest)
            self.assertEqual((dest/'sector0-read1.bin').read_bytes(), b'a'*16384)
        self.assertEqual([c[0] for c in boot.mock_calls], [
            'read_memory_data', 'read_memory_data', 'erase_memory',
            'write_memory_data', 'read_memory_data'])
        boot.erase_memory.assert_called_once_with([0])

    def test_verification_failure_is_reported(self):
        boot = Mock()
        boot.read_memory_data.side_effect = [b'a'*16384, b'a'*16384, b'wrong']
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaisesRegex(RuntimeError, 'verification failed'):
                module.program(boot, b'new firmware', Path(folder)/'backup')


if __name__ == '__main__':
    unittest.main()
