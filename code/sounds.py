from ev3dev.ev3 import Sound
"""

to test in temrinal run the following command:
python3 -c "import sounds; sounds.capture()"
"""

def ready():
    Sound.speak("Ready!")


def start():
    Sound.tone(1000, 150)


def capture():
    Sound.tone([
        (600, 100, 0),
        (900, 100, 0)
    ])


def delivery():
    Sound.tone([
        (600, 100, 0),
        (800, 100, 0),
        (1200, 100, 0)
    ])


def give_up():
    Sound.tone([
        (800, 150, 0),
        (400, 150, 0)
    ])


def win():
    Sound.tone([
        (523, 150, 0),
        (659, 150, 0),
        (784, 150, 0),
        (1047, 400, 0)
    ])


def lose():
    Sound.tone([
        (784, 200, 0),
        (659, 200, 0),
        (523, 200, 0),
        (262, 400, 0)
    ])


def tie():
    Sound.tone([
        (600, 100, 0),
        (600, 100, 0),
        (900, 250, 0)
    ])