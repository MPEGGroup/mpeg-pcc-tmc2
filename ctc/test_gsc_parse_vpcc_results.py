import tempfile
import unittest
from pathlib import Path

from gsc_parse_vpcc_results import parse_bitstream_file


class PackedMapParsingTests(unittest.TestCase):
    def test_packed_map_bytes_include_all_indices(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "bitstream.txt"
            path.write_text(
                "[ 2-7] PackedMapIndex ........ = 0 u(8)\n"
                "[ 10-0] } ~v3cUnit(V3C_PVD)\n"
                "[ 2-7] PackedMapIndex ........ = 3 u(8)\n"
                "[ 20-0] } ~v3cUnit(V3C_PVD)\n"
                "[ 2-7] PackedMapIndex ........ = 4 u(8)\n"
                "[ 30-0] } ~v3cUnit(V3C_PVD)\n"
                "[ 2-7] PackedMapIndex ........ = 9 u(8)\n"
                "[ 40-0] } ~v3cUnit(V3C_PVD)\n"
            )
            result = parse_bitstream_file(str(path))

        self.assertEqual(result["packed0_Byte"], 10)
        self.assertEqual(result["packed3_Byte"], 20)
        self.assertEqual(result["packed4plus_Byte"], 70)
        self.assertEqual(result["packed1_Byte"], 0)


if __name__ == "__main__":
    unittest.main()
