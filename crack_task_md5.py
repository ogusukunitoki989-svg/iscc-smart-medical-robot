#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
task_md5.xlsx 任务还原工具（配套拆分任务名的 MD5 记录功能）

干什么
  读 task_md5.xlsx 里的 MD5 值（一列，一行一个）。每两行依次是
  字母组合和数字，如 ABC、1，合起来还原为 ABC1。
  原理：预先计算 7 个合法字母组合和 4 个数字的 MD5，逐项比对。

用法
  python crack_task_md5.py                    # 默认读脚本同目录的 task_md5.xlsx
  python crack_task_md5.py /path/to/xxx.xlsx  # 或指定别的文件

输出
  每两行输出一个任务；查不到或顺序错误时标 ???。
"""
import os
import sys
import hashlib


def log(msg):
    """py2/py3 通用打印：py2 下中文 unicode 先编码成 utf-8 再打。"""
    if sys.version_info[0] < 3 and not isinstance(msg, bytes):
        msg = msg.encode("utf-8")
    print(msg)


COMBOS = ("A", "B", "C", "AB", "BC", "AC", "ABC")
NUMBERS = ("1", "2", "3", "4")


def md5_of(text):
    return hashlib.md5(text.encode("utf-8")).hexdigest()


COMBO_MD5 = dict((md5_of(text), text) for text in COMBOS)
NUMBER_MD5 = dict((md5_of(text), text) for text in NUMBERS)


def crack_pair(combo_md5, number_md5):
    """按字母组合、数字的固定顺序还原任务；任一项无效则返回 None。"""
    combo = COMBO_MD5.get(combo_md5.strip().lower())
    number = NUMBER_MD5.get(number_md5.strip().lower())
    return combo + number if combo and number else None


def main():
    if len(sys.argv) > 1:
        xlsx_path = sys.argv[1]
    else:
        xlsx_path = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                 "task_md5.xlsx")

    if not os.path.isfile(xlsx_path):
        log(u"找不到文件: %s" % xlsx_path)
        return 1

    try:
        from openpyxl import load_workbook
    except Exception as e:
        log(u"缺 openpyxl 库(%s), 先跑: pip install --user openpyxl" % e)
        return 1

    wb = load_workbook(xlsx_path)
    ws = wb.active

    log(u"===== %s 任务还原结果 =====" % os.path.basename(xlsx_path))
    values = []
    for row in ws.rows:
        if not row:
            continue
        val = row[0].value
        if val is None or str(val).strip() == "":
            continue
        values.append(str(val).strip())

    for offset in range(0, len(values), 2):
        combo_md5 = values[offset]
        number_md5 = values[offset + 1] if offset + 1 < len(values) else None
        number = offset // 2 + 1
        if number_md5 is None:
            log(u"第 %d 组: %s -> ??? (缺少数字 MD5)" % (number, combo_md5))
            continue
        name = crack_pair(combo_md5, number_md5)
        if name:
            log(u"第 %d 组: %s + %s -> %s" %
                (number, combo_md5, number_md5, name))
        else:
            log(u"第 %d 组: %s + %s -> ??? (字母组合或数字 MD5 无效)" %
                (number, combo_md5, number_md5))
    log(u"==========================")
    if not values:
        log(u"(表里没有 MD5 值)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
