"""matplotlib 한글 폰트 설정 (Ubuntu: sudo apt install fonts-nanum 권장)."""


def setup_korean_font():
    import matplotlib
    from matplotlib import font_manager
    names = {f.name for f in font_manager.fontManager.ttflist}
    for cand in ('NanumGothic', 'Noto Sans CJK KR', 'Noto Sans KR', 'Malgun Gothic',
                 'AppleGothic', 'Noto Sans CJK JP', 'Noto Sans CJK SC'):
        if cand in names:
            matplotlib.rcParams['font.family'] = cand
            break
    matplotlib.rcParams['axes.unicode_minus'] = False
