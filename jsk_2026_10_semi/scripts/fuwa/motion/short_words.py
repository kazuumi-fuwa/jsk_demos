"""What the operator types. One short word per KIND of step; the full phrase still works.

Pure helpers, no ROS. A phrase without a short word (e.g. 'DESCEND UNCHECKED', 'SAFE POSE
UNCHECKED', 'OPEN HANDS WHILE LOW') skips a check and must be typed in full.
"""
_PREFIX = {'EXECUTE ': 'go', 'WALK ': 'walk', 'TURN ': 'turn', 'SIDESTEP ': 'side'}
_EXACT = {
    'UPDATE HARDWARE SCENE': 'ok', 'SWEEP HARDWARE SCENE': 'ok',
    'GRASP CLOTH': 'grasp', 'CLOTH GRASPED': 'held', 'CLOTH ATTACHED': 'held',
    'OPEN BOTH HANDS': 'open', 'HANDS OPEN': 'open', 'CLOTH DETACHED': 'off',
    'CLOTH REMOVED': 'clear', 'CLOSE BOTH HANDS': 'close', 'SAFE POSE': 'safe',
}
ANSWERS = {'cam': 'CAMERA', 'est': 'ESTIMATE', 'keep': 'CONTINUE DRAW',
           'hold': 'HOLD', 'open': 'RELEASE', 'back': 'RETRACE', 'safe': 'SAFE POSE'}
STAGES = {
    'TURN_TO_CLOTH': '右へ回って布の台を向く', 'TURN_TO_CLOTH_FIX': '布に正対するよう向きを直す',
    'WALK_TO_VIEW': '布が全部見える所まで歩く',
    'PICK_APPROACH': '布の台へ近づく', 'PICK_PREGRASP': '両手を布の角の手前へ出す',
    'SCOOP_READY': '手のひらを上に向けて構える', 'PICK_SCOOP': '垂れた布を下からすくう',
    'PICK_PULL': '握ったまま台の下から手前へ引く',
    'PICK_DESCEND': '両手を布まで下ろす', 'PICK_LIFT': '布を持ち上げる',
    'GRASP': '布をつかむ', 'HANDOVER': '布を手に受け取る', 'RELEASE': '布から手を離す',
    'OPEN_HANDS': '両手を開く', 'CLOSE_HANDS': '両手を閉じる',
    'LIFT': '布を持って歩く姿勢にする', 'WALK_FROM_CLOTH': '布の台から後ろへ下がる',
    'TURN_TO_TABLE': '左へ回って机を向く', 'TURN_TO_TABLE_FIX': '机に正対するよう向きを直す',
    'ALIGN_TURN': '机に正対するよう向きを直す', 'ALIGN_SIDE': '机の真ん中に来るよう横に歩く',
    'PREPARE': '布を受け取る姿勢にする', 'APPROACH': '机へ歩く', 'LOWER': '布の先を机に下ろす',
    'DRAW': '机の際まで歩いて布を引き込む', 'SPREAD': '腕を前へ出して布を広げる',
    'RAISE': '手を真上に上げる', 'BACK': '手を手前に戻す', 'WALK_BACK': '机から後ろへ下がる', 'SAFE POSE': '安全姿勢に戻す',
}


def short(phrase):
    """The word to type for a confirmation phrase (the phrase itself if it has none)."""
    if phrase in _EXACT:
        return _EXACT[phrase]
    return next((word for prefix, word in _PREFIX.items() if phrase.startswith(prefix)), phrase)


def accepted(text, phrase):
    text = ' '.join(text.split())
    word = short(phrase)
    return text == phrase or (word != phrase and text.lower() == word)


def expand(text):
    """Short answers to the measurement and recovery questions -> the full word."""
    return ANSWERS.get(text.strip().lower(), text)


def describe(stage):
    """Japanese one-liner for a stage name such as SPREAD_2 or PICK_APPROACH_1 (empty if unknown)."""
    names = [k for k in STAGES if stage == k or stage.startswith((k + '_', k + ' '))]
    return STAGES[max(names, key=len)] if names else ''


class SafeRequested(RuntimeError):
    """The operator typed safe: stop what is going on and offer the safe pose."""
    def __init__(self):
        super().__init__('safe was typed')


def is_safe(text):
    return text.strip().lower() == 'safe'


def typed_safe():
    """True if safe + Enter was typed since the last look. Never waits; other lines are dropped."""
    import select
    import sys
    try:
        if not sys.stdin.isatty():
            return False
        while select.select([sys.stdin], [], [], 0)[0]:
            line = sys.stdin.readline()
            if is_safe(line):
                return True
            if not line:
                return False
    except (OSError, ValueError):
        pass
    return False
