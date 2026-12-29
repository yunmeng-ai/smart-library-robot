import re
from pathlib import Path


def load_position_mapping(file_path: str | Path):
    mapping = {}
    pattern = re.compile(r"\（\s*(\d+)\s*，\s*(\d+)\s*\）\s*([0-9A-Fa-f]+)")
    path = Path(file_path)

    try:
        with open(path, "r", encoding="utf-8") as f:
            for line_num, line in enumerate(f, 1):
                line = line.strip()
                if not line:
                    continue

                match = pattern.match(line)
                if match:
                    row = int(match.group(1))
                    col = int(match.group(2))
                    card_id = match.group(3).upper()
                    mapping[card_id] = (row, col)
                else:
                    print(f"警告：第{line_num}行格式无效，已跳过 → {line}")
    except FileNotFoundError as e:
        raise RuntimeError(f"未找到坐标文件 {path}") from e
    except Exception as e:
        raise RuntimeError(f"解析坐标文件失败：{e}") from e

    return mapping


def extract_hid_part(full_uid: str):
    if isinstance(full_uid, str) and len(full_uid) >= 22:
        hid = full_uid[14:22]
        return hid if len(hid) == 8 else None
    return None

