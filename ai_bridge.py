#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Monitor 里的两种 AI 发送通路。

1. OpenAI 兼容 API / 中转站：页面里填写 API Key、地址和模型；配置保存在本机，可反复修改。
   除 DeepSeek 官方接口外，也支持任意 OpenAI 兼容中转站、代理或本地模型服务。
2. 本机 DeepSeek Harness：把提示送到当前桌面 DSH 会话的输入框。
"""

from __future__ import annotations

import ctypes
import json
import os
import time
import urllib.error
import urllib.request
from urllib.parse import urlsplit, urlunsplit
from pathlib import Path

try:
    import tkinter as tk
    from tkinter import scrolledtext
except ImportError:  # pragma: no cover - Windows Tk 一般都有
    tk = None
    scrolledtext = None

DEFAULT_BASE_URL = "https://api.deepseek.com/chat/completions"
DEFAULT_MODEL = "deepseek-chat"
CONFIG_DIR = Path(os.environ.get("APPDATA") or Path.home()) / "DSH-MotorMonitor"
CONFIG_PATH = CONFIG_DIR / "ai_config.json"
LAST_RESPONSE_PATH = CONFIG_DIR / "last_ai_response.txt"
_clipboard_root = None

SYSTEM_PROMPT = (
    "你在协助一个本地电机调试项目（T-0008，达妙 DM-S2325-1EC + ESP32-C5）。"
    "用户当前在电脑端曲线监测窗口里向你提问。请用中文回答，代码尽量给可编译的完整片段。"
    "你在 API 模式下不能直接读写本地工程、编译或烧录；"
    "若用户要求直接改代码、编译和烧录，请明确提示切换到“本机 DSH”模式。"
)


def load_config() -> dict:
    """读取本机 AI 配置；没有配置文件时返回默认值。"""
    cfg = {
        "api_key": "",
        "base_url": DEFAULT_BASE_URL,
        "model": DEFAULT_MODEL,
    }
    try:
        if CONFIG_PATH.exists():
            data = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
            if isinstance(data, dict):
                for key in cfg:
                    if isinstance(data.get(key), str):
                        cfg[key] = data[key]
    except Exception:  # noqa: BLE001
        pass
    return cfg


def save_config(cfg: dict) -> None:
    """把 API Key / 地址 / 模型保存到本机用户目录。"""
    data = {
        "api_key": str(cfg.get("api_key", "")).strip(),
        "base_url": str(cfg.get("base_url", DEFAULT_BASE_URL)).strip() or DEFAULT_BASE_URL,
        "model": str(cfg.get("model", DEFAULT_MODEL)).strip() or DEFAULT_MODEL,
    }
    CONFIG_DIR.mkdir(parents=True, exist_ok=True)
    CONFIG_PATH.write_text(
        json.dumps(data, ensure_ascii=False, indent=2) + "\n",
        encoding="utf-8",
    )
    try:
        os.chmod(CONFIG_PATH, 0o600)
    except Exception:  # noqa: BLE001
        pass


def _api_endpoint(base_url: str) -> str:
    """接受根地址、.../v1、或完整 .../chat/completions 的中转站地址。"""
    url = (base_url or DEFAULT_BASE_URL).strip()
    if not url:
        url = DEFAULT_BASE_URL
    parts = urlsplit(url)
    path = parts.path.rstrip("/")
    if not path.endswith("/chat/completions"):
        path = (path + "/chat/completions") if path else "/chat/completions"
    return urlunsplit((parts.scheme, parts.netloc, path, parts.query, parts.fragment))


def ask_deepseek(prompt: str, config: dict | None = None) -> str:
    """同步调用 OpenAI 兼容的聊天接口（DeepSeek、中转站、本地服务）。"""
    cfg = config or load_config()
    api_key = str(cfg.get("api_key", "")).strip()
    if not api_key:
        raise RuntimeError("还没有填写 API Key；请点击“API 设置”输入并保存。")

    url = _api_endpoint(cfg.get("base_url", DEFAULT_BASE_URL))
    model = str(cfg.get("model", DEFAULT_MODEL)).strip() or DEFAULT_MODEL
    body = {
        "model": model,
        "messages": [
            {"role": "system", "content": SYSTEM_PROMPT},
            {"role": "user", "content": prompt},
        ],
        "stream": False,
        "temperature": 0.2,
        "max_tokens": 2048,
    }
    req = urllib.request.Request(
        url,
        data=json.dumps(body, ensure_ascii=False).encode("utf-8"),
        headers={
            "Authorization": f"Bearer {api_key}",
            "Content-Type": "application/json",
            "Accept": "application/json",
            "User-Agent": "T0008-MotorMonitor/1.0",
        },
        method="POST",
    )
    try:
        with urllib.request.urlopen(req, timeout=120) as resp:
            raw = resp.read().decode("utf-8", errors="replace")
    except urllib.error.HTTPError as exc:
        detail = ""
        try:
            detail = exc.read().decode("utf-8", errors="replace")[:1200]
        except Exception:  # noqa: BLE001
            pass
        raise RuntimeError(f"API 返回 HTTP {exc.code}: {detail or exc.reason}") from exc
    except urllib.error.URLError as exc:
        raise RuntimeError(f"连接 API 失败: {exc.reason}") from exc

    try:
        data = json.loads(raw)
        content = data["choices"][0]["message"]["content"]
        if not isinstance(content, str):
            raise TypeError("content 不是字符串")
        return content
    except Exception as exc:  # noqa: BLE001
        raise RuntimeError(f"API 响应格式异常: {raw[:1200]}") from exc


def _clipboard_set(parent, text: str) -> None:
    """把文本放到 Windows 剪贴板；parent 是活的 Tk 窗口时直接使用它。"""
    global _clipboard_root
    if tk is None:
        raise RuntimeError("当前 Python 没有 tkinter，无法使用剪贴板。")
    root = parent
    temp_root = None
    if root is None:
        temp_root = tk.Tk()
        temp_root.withdraw()
        root = temp_root
        _clipboard_root = temp_root
    try:
        root.clipboard_clear()
        root.clipboard_append(text)
        root.update()
    except Exception as exc:  # noqa: BLE001
        raise RuntimeError(f"写入剪贴板失败: {exc}") from exc


def _find_dsh_window():
    """查找桌面 DeepSeek Harness 主窗口。"""
    user32 = ctypes.windll.user32
    found = []

    @ctypes.WINFUNCTYPE(ctypes.c_bool, ctypes.c_void_p, ctypes.c_void_p)
    def callback(hwnd, _lparam):
        if not user32.IsWindowVisible(hwnd):
            return True
        length = user32.GetWindowTextLengthW(hwnd)
        if length:
            buf = ctypes.create_unicode_buffer(length + 1)
            user32.GetWindowTextW(hwnd, buf, length + 1)
            title = buf.value
            if "DeepSeek Harness" in title:
                found.append((int(hwnd), title))
        return True

    user32.EnumWindows(callback, 0)
    return found[0] if found else (0, "")


def send_to_dsh(prompt: str, parent=None) -> str:
    """把一条提示送到本机 DeepSeek Harness 的当前对话输入框并回车。

    注意：这是桌面窗口自动化，不是 DSH 的公共 API。DSH 正在生成回复时，
    输入框可能被隐藏/禁用；请等当前回复结束后再使用。
    """
    prompt = prompt.strip()
    if not prompt:
        return "提示为空，未发送。"
    hwnd, title = _find_dsh_window()
    if not hwnd:
        raise RuntimeError("没有找到 DeepSeek Harness 窗口，请先打开它。")

    user32 = ctypes.windll.user32
    _clipboard_set(parent, prompt)

    class RECT(ctypes.Structure):
        _fields_ = [("left", ctypes.c_long), ("top", ctypes.c_long),
                    ("right", ctypes.c_long), ("bottom", ctypes.c_long)]

    rect = RECT()
    user32.GetWindowRect(hwnd, ctypes.byref(rect))
    # 桌面 DSH 主聊天区在左侧栏右边，输入框在窗口底部。
    click_x = rect.left + int((rect.right - rect.left) * 0.62)
    click_y = rect.top + int((rect.bottom - rect.top) * 0.93)

    user32.ShowWindow(hwnd, 9)
    user32.SetForegroundWindow(hwnd)
    time.sleep(0.35)
    user32.SetCursorPos(click_x, click_y)
    user32.mouse_event(0x0002, 0, 0, 0, 0)  # left down
    user32.mouse_event(0x0004, 0, 0, 0, 0)  # left up
    time.sleep(0.2)

    VK_CONTROL, VK_V, VK_RETURN = 0x11, 0x56, 0x0D
    for down, vk in ((True, VK_CONTROL), (True, VK_V), (False, VK_V), (False, VK_CONTROL)):
        user32.keybd_event(vk, 0, 0 if down else 0x0002, 0)
    time.sleep(0.15)
    user32.keybd_event(VK_RETURN, 0, 0, 0)
    user32.keybd_event(VK_RETURN, 0, 0x0002, 0)
    return f"已发送到本机 DeepSeek Harness 窗口：{title}；回复请在 DSH 对话里查看"


def open_settings(parent=None) -> None:
    """打开 API Key/地址/模型设置窗口；保存后立即生效，可反复修改。"""
    if tk is None:
        raise RuntimeError("当前 Python 没有 tkinter，无法打开 API 设置窗口。")

    cfg = load_config()
    temp_root = None
    if parent is None:
        temp_root = tk.Tk()
        temp_root.withdraw()
        parent = temp_root

    win = tk.Toplevel(parent)
    win.title("AI 设置 - OpenAI 兼容 API / 中转站")
    win.geometry("760x370")
    win.resizable(False, False)
    try:
        win.transient(parent)
        win.grab_set()
    except Exception:  # noqa: BLE001
        pass

    api_var = tk.StringVar(value=cfg.get("api_key", ""))
    url_var = tk.StringVar(value=cfg.get("base_url", DEFAULT_BASE_URL))
    model_var = tk.StringVar(value=cfg.get("model", DEFAULT_MODEL))
    show_key = tk.BooleanVar(value=False)
    status_var = tk.StringVar(value=f"保存在本机：{CONFIG_PATH}")

    def toggle_key():
        key_entry.configure(show="" if show_key.get() else "*")

    def do_save():
        url = url_var.get().strip()
        if url and not (url.startswith("http://") or url.startswith("https://")):
            status_var.set("API 地址必须以 http:// 或 https:// 开头")
            return
        try:
            save_config({
                "api_key": api_var.get().strip(),
                "base_url": url,
                "model": model_var.get().strip(),
            })
            status_var.set("已保存，可继续修改；下一次发送立即使用新配置。")
        except Exception as exc:  # noqa: BLE001
            status_var.set(f"保存失败: {exc}")

    tk.Label(win, text="API Key", anchor="w").grid(row=0, column=0, sticky="w", padx=14, pady=(16, 6))
    key_entry = tk.Entry(win, textvariable=api_var, show="*", width=58)
    key_entry.grid(row=0, column=1, sticky="we", padx=6, pady=(16, 6))
    key_entry.focus_set()
    tk.Checkbutton(win, text="显示密钥", variable=show_key, command=toggle_key).grid(
        row=0, column=2, sticky="w", padx=6, pady=(16, 6))

    tk.Label(win, text="API 地址 / 中转站", anchor="w").grid(row=1, column=0, sticky="w", padx=14, pady=6)
    tk.Entry(win, textvariable=url_var, width=58).grid(row=1, column=1, columnspan=2, sticky="we", padx=6, pady=6)

    tk.Label(win, text="模型", anchor="w").grid(row=2, column=0, sticky="w", padx=14, pady=6)
    tk.Entry(win, textvariable=model_var, width=58).grid(row=2, column=1, columnspan=2, sticky="we", padx=6, pady=6)

    tk.Button(win, text="保存", width=14, command=do_save).grid(
        row=3, column=1, sticky="e", padx=6, pady=(14, 6))
    tk.Label(win, textvariable=status_var, anchor="w", fg="#555555").grid(
        row=4, column=0, columnspan=3, sticky="we", padx=14, pady=(6, 6))
    tk.Label(
        win,
        text="支持任意 OpenAI 兼容接口：可填完整 .../chat/completions，或只填 .../v1 自动补全；"
             "模型名由中转站提供。",
        anchor="w", justify="left", fg="#666666", wraplength=720,
    ).grid(row=5, column=0, columnspan=3, sticky="we", padx=14, pady=(0, 12))

    win.columnconfigure(1, weight=1)
    win.protocol("WM_DELETE_WINDOW", win.destroy)
    if temp_root is not None:
        win.wait_window()


def show_response(parent, prompt: str, response: str) -> None:
    """新开一个可滚动窗口显示 AI 回复。"""
    if tk is None or scrolledtext is None:
        raise RuntimeError("当前 Python 没有 tkinter，无法显示 AI 回复窗口。")
    temp_root = None
    if parent is None:
        temp_root = tk.Tk()
        temp_root.withdraw()
        parent = temp_root
    try:
        CONFIG_DIR.mkdir(parents=True, exist_ok=True)
        LAST_RESPONSE_PATH.write_text(
            f"我的问题：\n{prompt}\n\nAI 回复：\n{response}\n", encoding="utf-8")
    except Exception:  # noqa: BLE001
        pass
    win = tk.Toplevel(parent)
    win.title("AI 回复")
    win.geometry("820x560")
    text = scrolledtext.ScrolledText(win, wrap="word", font=("Microsoft YaHei", 10))
    text.pack(fill="both", expand=True, padx=8, pady=(8, 4))
    text.insert("1.0", f"我的问题：\n{prompt}\n\nAI 回复：\n{response}")
    text.configure(state="disabled")
    tk.Button(win, text="关闭", width=12, command=win.destroy).pack(anchor="e", padx=8, pady=(0, 8))
    win.protocol("WM_DELETE_WINDOW", win.destroy)
    win.lift()
    win.focus_force()
    try:
        win.attributes("-topmost", True)
        def drop_topmost():
            try:
                win.attributes("-topmost", False)
            except Exception:  # noqa: BLE001
                pass
        win.after(1200, drop_topmost)
    except Exception:  # noqa: BLE001
        pass
    if temp_root is not None:
        win.wait_window()
