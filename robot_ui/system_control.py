"""Hybrid Linux desktop control: safe fast-path actions with Codex CLI fallback."""

import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import unicodedata
from urllib.parse import quote_plus, urlparse

try:
    from .content_policy import is_inappropriate_for_ceremony
except ImportError:  # Direct startup_layout.py launch
    from content_policy import is_inappropriate_for_ceremony


CODEX_FALLBACK_PATH = Path('/home/khoaiuh/.local/bin/codex')
MAX_REPLY_CHARS = 400

_SITE_SHORTCUTS = {
    'youtube': ('YouTube', 'https://www.youtube.com'),
    'google': ('Google', 'https://www.google.com'),
    'gmail': ('Gmail', 'https://mail.google.com'),
    'facebook': ('Facebook', 'https://www.facebook.com'),
    'iuh': ('IUH', 'https://iuh.edu.vn'),
    'khoa cong nghe dien': ('Khoa Công nghệ Điện IUH', 'https://feet.iuh.edu.vn'),
    'khoa dien': ('Khoa Công nghệ Điện IUH', 'https://feet.iuh.edu.vn'),
    'feet': ('Khoa Công nghệ Điện IUH', 'https://feet.iuh.edu.vn'),
}

_BLOCKED_PATTERNS = (
    # Destructive file / disk operations
    r'\brm\s+-[a-z]*[rf]',
    r'\brm\s+--recursive\b',
    r'\brmdir\b',
    r'\bmkfs(?:\.[a-z0-9]+)?\b',
    r'\bdd\s+if=',
    r'\bshred\b',
    r'\bwipe\b',
    r'\bformat\s+(?:o\s+dia|disk|drive|partition)\b',
    r'\bxoa\s+(?:het|toan\s+bo|tat\s+ca)\s+(?:file|tep|du\s+lieu|thu\s+muc)\b',
    r'\bxoa\s+(?:thu\s+muc|he\s+thong|o\s+dia)\b',
    # Privilege escalation / power / system administration
    r'\bsudo\b',
    r'\bsu\b(?:\s+-|\s+root|\s*$)',
    r'\bpasswd\b',
    r'\bshutdown\b',
    r'\bpoweroff\b',
    r'\breboot\b',
    r'\bhalt\b',
    r'\binit\s+[06]\b',
    r'\btat\s+may\b',
    r'\bkhoi\s+dong\s+lai\s+may\b',
    r'\bdang\s+xuat\b',
    r'\blog\s*out\b',
    r'\bsystemctl\s+(?:stop|disable|mask|restart)\b',
    r'\bchmod\s+(?:-r\s+)?777\b',
    r'\bchown\b',
    # Secrets / credentials
    r'openai\.key',
    r'(?:^|[\s/])\.env(?:\b|$)',
    r'auth\.json',
    r'/\.ssh\b',
    r'\bid_rsa\b',
    r'\bapi[\s_-]?key\b',
    r'\bmat\s+khau\b',
    r'\bpassword\b',
    r'\btoken\b',
    r'\bsecret\b',
    # Workspace / code modification / killing robot stack
    r'\bgit\s+(?:reset|push|clean|checkout)\b',
    r'\bsua\s+(?:code|ma\s+nguon)\b',
    r'\bchinh\s+sua\s+(?:code|ma\s+nguon)\b',
    r'\bxoa\s+(?:code|ma\s+nguon|repo)\b',
    r'\bpkill\b.*\bpython',
    r'\bkillall\b.*\bpython',
    r'\bros2\b',
    r'\bstartup_layout\b',
    r'/etc/',
)

_BLOCKED_REGEXES = tuple(re.compile(pat, re.IGNORECASE) for pat in _BLOCKED_PATTERNS)

_CLEAN_DOMAIN_RE = re.compile(
    r'^(?:[a-z0-9](?:[a-z0-9-]{0,61}[a-z0-9])?\.)+(?:com|vn|org|net|edu|io|gov|ai|dev|info|me|tv|co)(?:/[^\s]*)?$',
    re.IGNORECASE,
)


def _normalize(text):
    lowered = (text or '').lower().replace('đ', 'd')
    decomposed = unicodedata.normalize('NFKD', lowered)
    return ' '.join(''.join(ch for ch in decomposed if not unicodedata.combining(ch)).split())


def _desktop_env():
    env = os.environ.copy()
    env.setdefault('DISPLAY', ':0')
    local_bin = str(Path.home() / '.local' / 'bin')
    path_parts = [p for p in env.get('PATH', '').split(os.pathsep) if p]
    if local_bin not in path_parts:
        env['PATH'] = os.pathsep.join([local_bin] + path_parts)
    if 'XDG_RUNTIME_DIR' not in env:
        runtime_dir = f'/run/user/{os.getuid()}'
        if os.path.isdir(runtime_dir):
            env['XDG_RUNTIME_DIR'] = runtime_dir
    if 'DBUS_SESSION_BUS_ADDRESS' not in env:
        bus_path = Path(env.get('XDG_RUNTIME_DIR', f'/run/user/{os.getuid()}')) / 'bus'
        if bus_path.exists():
            env['DBUS_SESSION_BUS_ADDRESS'] = f'unix:path={bus_path}'
    if 'XAUTHORITY' not in env:
        xauth = Path.home() / '.Xauthority'
        if xauth.exists():
            env['XAUTHORITY'] = str(xauth)
    return env


def _launch_gui(argv):
    subprocess.Popen(
        argv,
        env=_desktop_env(),
        stdin=subprocess.DEVNULL,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        start_new_session=True,
        close_fds=True,
    )


def _find_browser():
    for name in ('firefox', 'google-chrome', 'chromium', 'chromium-browser', 'xdg-open'):
        path = shutil.which(name)
        if path:
            return path
    return 'firefox'


def _find_codex():
    found = shutil.which('codex')
    if found:
        return found
    if CODEX_FALLBACK_PATH.is_file() and os.access(CODEX_FALLBACK_PATH, os.X_OK):
        return str(CODEX_FALLBACK_PATH)
    return None


def _open_url(url):
    parsed = urlparse(url)
    if parsed.scheme not in ('http', 'https') or not parsed.netloc:
        raise ValueError('Only http/https URLs are allowed')
    _launch_gui([_find_browser(), url])


def check_system_command_safety(command_text, language='vi'):
    english = language == 'en'
    raw = (command_text or '').strip()
    if not raw:
        return False, (
            'The system command is empty.' if english
            else 'Lệnh điều khiển hệ thống đang trống.'
        )
    if is_inappropriate_for_ceremony(raw):
        return False, (
            'I cannot execute requests with inappropriate or adult content.' if english
            else 'Mình không thể thực hiện yêu cầu có nội dung không phù hợp.'
        )
    normalized = _normalize(raw)
    for regex in _BLOCKED_REGEXES:
        if regex.search(raw) or regex.search(normalized):
            return False, (
                'For safety, I blocked this command because it may modify system files, access secrets, stop robot services, or run destructive actions.'
                if english else
                'Vì lý do an toàn, mình đã chặn lệnh này vì có thể ảnh hưởng hệ thống, mã nguồn, dịch vụ robot hoặc dữ liệu nhạy cảm.'
            )
    return True, ''


def _strip_politeness(norm_text):
    text = norm_text.strip(' ,.!?')
    text = re.sub(
        r'^(?:(?:yumi oi|yumi|mi oi|my oi|robot oi|ban oi|hay|vui long|lam on|giup toi|ho toi|dum toi|gium toi|please|can you|could you)\s+)+',
        '',
        text,
    )
    text = re.sub(
        r'(?:\s+(?:giup toi|ho toi|dum toi|gium toi|di|nhe|nha|a|ngay|voi|please))+$',
        '',
        text,
    )
    return text.strip()


def _extract_raw_youtube_query(raw_text):
    """Preserve Vietnamese diacritics when searching YouTube."""
    cleaned = raw_text.strip().strip(' ,.!?')
    patterns = (
        r'^(?:hãy|vui lòng|làm ơn)?\s*(?:mở|bật)\s+youtube\s+(?:và\s+)?(?:tìm|tìm kiếm|mở|phát|nghe|xem)\s+(?:bài\s+|video\s+|nhạc\s+)?(.+)$',
        r'^(?:hãy|vui lòng|làm ơn)?\s*(?:tìm|tìm kiếm|mở|phát|nghe|xem)\s+(?:bài\s+|video\s+)?(.+?)\s+(?:trên|ở|o)\s+youtube$',
        r'^(?:please\s+)?(?:open\s+youtube\s+(?:and\s+)?(?:search|play|find)|(?:search|play|find)(?:\s+for)?\s+(.+?)\s+on\s+youtube)(?:\s+(.+))?$',
    )
    for idx, pat in enumerate(patterns):
        match = re.match(pat, cleaned, flags=re.IGNORECASE)
        if not match:
            continue
        query = (match.group(1) or (match.group(2) if idx == 2 else '') or '').strip(' "\'')
        query = re.sub(r'\s+(?:giúp tôi|hộ tôi|dùm tôi|giùm tôi|nhé|nha|đi|ạ)$', '', query, flags=re.IGNORECASE).strip()
        if query:
            return query
    return None


def _match_fast_path(command_text):
    """Return an action tuple (kind, arg, display) or None if Codex should handle it."""
    raw = (command_text or '').strip()
    if not raw:
        return None
    norm = _strip_politeness(_normalize(raw))

    # 1. Close browser / YouTube
    if re.fullmatch(r'(?:dong|tat|thoat)\s+(?:youtube|trinh duyet|firefox|chrome)|close\s+(?:youtube|browser|firefox|chrome)', norm):
        return ('close_browser', '', 'Firefox')

    # 2. Volume control
    if re.fullmatch(r'(?:tat tieng|im lang|mute(?: audio| sound| volume)?)', norm):
        return ('volume_mute', '1', 'mute')
    if re.fullmatch(r'(?:bat tieng|mo tieng|bo tat tieng|unmute(?: audio| sound| volume)?)', norm):
        return ('volume_mute', '0', 'unmute')
    vol_set = re.fullmatch(
        r'(?:(?:chinh|dat|set)\s+)?(?:am luong|loa|volume)(?:\s+(?:thanh|len|xuong|to|at))?\s+(\d{1,3})\s*%?',
        norm,
    )
    if vol_set:
        pct = max(0, min(100, int(vol_set.group(1))))
        return ('volume_set', f'{pct}%', f'{pct}%')
    if re.fullmatch(r'(?:tang\s+(?:am luong|loa|tieng)|(?:am luong|loa|tieng)\s+to\s+len|volume\s+up|increase\s+volume|turn\s+volume\s+up)', norm):
        return ('volume_delta', '+10%', '+10%')
    if re.fullmatch(r'(?:giam\s+(?:am luong|loa|tieng)|(?:am luong|loa|tieng)\s+nho\s+lai|volume\s+down|decrease\s+volume|turn\s+volume\s+down)', norm):
        return ('volume_delta', '-10%', '-10%')

    # 3. YouTube search / play
    yt_query = _extract_raw_youtube_query(raw)
    if yt_query:
        return ('open_url', f'https://www.youtube.com/results?search_query={quote_plus(yt_query)}', f'YouTube: {yt_query}')

    # 4. Open explicit URL or clean domain
    url_match = re.fullmatch(r'(?:mo|bat|truy cap|open|go to)\s+(?:trang\s+|web\s+|website\s+|link\s+)?(https?://\S+)', raw.strip(), flags=re.IGNORECASE)
    if url_match:
        url = url_match.group(1).rstrip('.,;!?)')
        parsed = urlparse(url)
        if parsed.scheme in ('http', 'https') and parsed.netloc:
            return ('open_url', url, parsed.netloc)

    domain_match = re.fullmatch(r'(?:mo|bat|truy cap|open|go to)\s+(?:trang\s+|web\s+|website\s+)?([a-z0-9.-]+\.[a-z]{2,}(?:/[^\s]*)?)', norm)
    if domain_match:
        domain = domain_match.group(1).rstrip('.,;!?)')
        if _CLEAN_DOMAIN_RE.match(domain):
            return ('open_url', f'https://{domain}', domain)

    # 5. Named website shortcuts
    site_match = re.fullmatch(r'(?:mo|bat|truy cap|open)\s+(?:trang\s+|web\s+|website\s+)?(.+)', norm)
    if site_match:
        target = site_match.group(1).strip()
        if target in _SITE_SHORTCUTS:
            label, url = _SITE_SHORTCUTS[target]
            return ('open_url', url, label)

    # 6. Common desktop apps
    app_map = (
        (r'(?:mo|bat|open)\s+(?:trinh duyet|firefox)', 'firefox', 'Firefox'),
        (r'(?:mo|bat|open)\s+(?:terminal|cua so lenh|dong lenh)', 'terminal', 'Terminal'),
        (r'(?:mo|bat|open)\s+(?:quan ly tep|thu muc|file manager|files|nautilus)', 'files', 'Files'),
        (r'(?:mo|bat|open)\s+(?:may tinh|calculator|calc)', 'calculator', 'Calculator'),
        (r'(?:mo|bat|open)\s+(?:cai dat|settings)', 'settings', 'Settings'),
    )
    for pat, app_key, label in app_map:
        if re.fullmatch(pat, norm):
            return ('open_app', app_key, label)

    return None


def is_fast_path_command(command_text):
    return _match_fast_path(command_text) is not None


def _run_fast_path(action, language='vi'):
    english = language == 'en'
    kind, arg, label = action
    env = _desktop_env()
    try:
        if kind == 'open_url':
            _open_url(arg)
            if label.startswith('YouTube: '):
                q = label[len('YouTube: '):]
                return True, (
                    f'Opened YouTube search for {q}.' if english
                    else f'Mình đã mở YouTube và tìm {q}.'
                )
            return True, (
                f'Opened {label}.' if english else f'Mình đã mở {label}.'
            )
        if kind == 'close_browser':
            for proc_name in ('firefox', 'google-chrome', 'chromium'):
                subprocess.run(['pkill', '-x', proc_name], env=env, check=False, timeout=5)
            return True, (
                'Closed the browser.' if english else 'Mình đã đóng trình duyệt.'
            )
        if kind == 'volume_mute':
            subprocess.run(['pactl', 'set-sink-mute', '@DEFAULT_SINK@', arg], env=env, check=True, timeout=5)
            if arg == '1':
                return True, ('Muted audio.' if english else 'Mình đã tắt tiếng.')
            return True, ('Unmuted audio.' if english else 'Mình đã bật lại tiếng.')
        if kind == 'volume_set':
            subprocess.run(['pactl', 'set-sink-volume', '@DEFAULT_SINK@', arg], env=env, check=True, timeout=5)
            return True, (
                f'Set volume to {arg}.' if english else f'Mình đã chỉnh âm lượng về {arg}.'
            )
        if kind == 'volume_delta':
            subprocess.run(['pactl', 'set-sink-volume', '@DEFAULT_SINK@', arg], env=env, check=True, timeout=5)
            if arg.startswith('+'):
                return True, ('Increased volume.' if english else 'Mình đã tăng âm lượng.')
            return True, ('Decreased volume.' if english else 'Mình đã giảm âm lượng.')
        if kind == 'open_app':
            candidates = {
                'firefox': ['firefox'],
                'terminal': ['gnome-terminal', 'x-terminal-emulator'],
                'files': ['nautilus', 'xdg-open'],
                'calculator': ['gnome-calculator'],
                'settings': ['gnome-control-center'],
            }[arg]
            executable = next((shutil.which(c) for c in candidates if shutil.which(c)), None)
            if not executable:
                return False, (
                    f'Could not find {label} on this computer.' if english
                    else f'Mình chưa tìm thấy ứng dụng {label} trên máy.'
                )
            argv = [executable, str(Path.home())] if Path(executable).name == 'xdg-open' else [executable]
            _launch_gui(argv)
            return True, (
                f'Opened {label}.' if english else f'Mình đã mở {label}.'
            )
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        return False, (
            f'Could not execute that action ({type(exc).__name__}).' if english
            else f'Chưa thực hiện được thao tác đó ({type(exc).__name__}).'
        )
    return False, ('Unsupported action.' if english else 'Thao tác chưa được hỗ trợ.')


def _sanitize_codex_reply(text):
    cleaned = (text or '').strip()
    cleaned = re.sub(r'```[\s\S]*?```', '', cleaned)
    cleaned = re.sub(r'[`*_#]+', '', cleaned)
    cleaned = ' '.join(cleaned.split())
    if len(cleaned) > MAX_REPLY_CHARS:
        cleaned = cleaned[:MAX_REPLY_CHARS - 1].rstrip() + '…'
    return cleaned


def _run_codex_system_command(command_text, language='vi', timeout=60):
    english = language == 'en'
    codex_bin = _find_codex()
    if not codex_bin:
        return False, (
            'Codex CLI is not installed or not found on this machine.'
            if english else
            'Mình không tìm thấy Codex CLI trên máy để thực hiện yêu cầu này.'
        )

    reply_lang = 'English' if english else 'Vietnamese'
    wrapped_prompt = (
        'You are executing a safe Linux desktop command requested by the user through a robot UI.\n'
        f'User request: {command_text}\n'
        'Strict rules:\n'
        '- Execute only safe, non-destructive desktop or read-only system commands.\n'
        '- Always launch GUI apps/browsers detached (for example: nohup firefox "https://..." >/dev/null 2>&1 &) so commands exit immediately.\n'
        '- Strictly refuse destructive actions (rm -rf, sudo, shutdown, reboot, mkfs, dd), '
        'any edits to /home/khoaiuh/yumi_phat_bang or system configuration files, '
        'any stopping of ROS 2/Docker/UI processes, or reading secrets/keys (.env, openai.key, auth.json, ~/.ssh).\n'
        f'- Return a concise 1-2 sentence plain-text summary in {reply_lang}, suitable for speech, with no markdown or emoji.'
    )

    with tempfile.TemporaryDirectory() as tmpdir:
        out_path = os.path.join(tmpdir, 'last_message.txt')
        cmd = [
            codex_bin, 'exec',
            '--ephemeral',
            '--skip-git-repo-check',
            '-s', 'danger-full-access',
            '--color', 'never',
            '-o', out_path,
            wrapped_prompt,
        ]
        try:
            result = subprocess.run(
                cmd,
                cwd=str(Path.home()),
                env=_desktop_env(),
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                timeout=timeout,
                check=False,
            )
            output = ''
            if os.path.exists(out_path):
                output = Path(out_path).read_text(encoding='utf-8', errors='replace')
            summary = _sanitize_codex_reply(output)
        except subprocess.TimeoutExpired:
            return False, (
                'The system command took too long and timed out.'
                if english else
                'Lệnh hệ thống chạy quá thời gian chờ nên mình đã dừng lại.'
            )
        except OSError as exc:
            return False, (
                f'Could not start Codex CLI ({type(exc).__name__}).'
                if english else
                f'Không khởi chạy được Codex CLI ({type(exc).__name__}).'
            )

    if result.returncode != 0:
        return False, summary or (
            'Codex could not complete that system command.'
            if english else
            'Codex chưa thực hiện thành công yêu cầu hệ thống đó.'
        )
    return True, summary or (
        'Completed the system command.' if english else 'Mình đã thực hiện xong yêu cầu hệ thống.'
    )


def execute_system_command(command_text, language='vi', timeout=60):
    """Validate and run a system command. Returns (ok, message, method)."""
    safe, reason = check_system_command_safety(command_text, language=language)
    if not safe:
        return False, reason, 'blocked'
    action = _match_fast_path(command_text)
    if action is not None:
        ok, msg = _run_fast_path(action, language=language)
        return ok, msg, 'fast'
    ok, msg = _run_codex_system_command(command_text, language=language, timeout=timeout)
    return ok, msg, 'codex'
