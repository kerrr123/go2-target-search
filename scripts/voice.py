"""语音指令：音频文件 -> 文本 -> 目标词表 -> /target_query + /search/trigger。

用法：
    python3 voice.py <音频文件> [--model small]

音频格式：wav / webm(opus) / ogg(opus) / mp3 / m4a(AAC) 均可直接识别。
faster-whisper 内部用 PyAV（`av`，随 faster-whisper 安装在 ~/go2/venv 里）
解码音频，因此不依赖系统 ffmpeg；浏览器 MediaRecorder 录出的
webm/opus、ogg/opus 或 m4a 可以直接作为输入（已用 decode_audio 实测）。
语音输入的音频由 scripts/web/server.py 的 POST /api/voice 保存到
~/go2/voice_uploads/ 后传给本脚本；CLI 用法保持兼容。

识别出的中文句子里找「物体 + 颜色」，交给 query_send.parse 转成英文词表。

⚠️ WSL 侧没有音频输入（没有 pactl/arecord，WSLg 音频输入也不可靠），
   所以录音要在浏览器（网页「语音输入」）或 Windows 做（自带录音机或手机），
   再把音频上传/放到 WSL 可读路径。
"""
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from query_send import parse, send  # noqa: E402


def transcribe(path, model_name='small'):
    """用 faster-whisper 识别中文。CPU + int8，small 模型约几秒。

    输入可以是 wav，也可以是 webm/ogg/mp3/m4a 等容器（由 PyAV 解码）。
    ⚠️ 必须先试 local_files_only=True：模型已缓存在 ~/.cache/huggingface。
       否则 huggingface_hub 会联网查 repo，环境里若带 SOCKS 代理就会报
       "Using SOCKS proxy, but the 'socksio' package is not installed"。
       缓存里没有再回退到联网。
    """
    from faster_whisper import WhisperModel

    try:
        model = WhisperModel(model_name, device='cpu', compute_type='int8',
                             local_files_only=True)
    except Exception:
        model = WhisperModel(model_name, device='cpu', compute_type='int8')
    segments, info = model.transcribe(path, language='zh', beam_size=5)
    text = ''.join(s.text for s in segments).strip()
    return text


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    model = 'small'
    for i, a in enumerate(sys.argv):
        if a == '--model' and i + 1 < len(sys.argv):
            model = sys.argv[i + 1]

    if not args:
        print(__doc__)
        return 1

    path = args[0]
    if not os.path.exists(path):
        print('文件不存在: %s' % path)
        return 1

    print('识别中（模型 %s）...' % model)
    text = transcribe(path, model)
    print('识别结果: %s' % text)

    words = parse(text)
    if words is None:
        print('没从这句话里解析出目标物体（用 python3 query_send.py --list 看支持哪些词）')
        return 1

    print('目标词表: %s' % words)
    send(words)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
