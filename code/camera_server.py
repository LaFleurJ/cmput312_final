"""
run on lab computer to stream camera feed to both laptops
Addition: shared timer

to start the timer run from one of the laptops:
curl -X POST http://localhost:8000/start


resources:
https://blog.miguelgrinberg.com/post/flask-video-streaming-revisited
- flask, often used for streaming video from a camera to a web page
- opencv, used for capturing video from a camera and processing it
- used in like security cameras etc, but good for live stream video from a server like we need
"""
import cv2
import threading
import time
from flask import Flask, Response, jsonify

app = Flask(__name__)
#cap = cv2.VideoCapture("http://172.28.11.129:4747/video") # droid cam
cap = cv2.VideoCapture(1)
# ask for 4:3: the phone's default 16:9 crops the top and bottom of its sensor.
# A size the camera can't do is silently replaced, so print what we really got.
cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1440)
print("camera: %dx%d" % (cap.get(cv2.CAP_PROP_FRAME_WIDTH), cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))

# shared frame for both laptops
frame = None
frame_number = 0
lock = threading.Lock()

# shared game timer for both laptops
GAME_DURATION = 180  # seconds
game_start = None
timer_lock = threading.Lock()


def capture_frames():
    """
    read frames from the camera on the lab computer
    store the latest frame for both laptops to use
    """
    global frame, frame_number

    while True:
        success, new_frame = cap.read()
        if not success:
            break

        # convert frame to jpg for streaming
        success, buffer = cv2.imencode(".jpg", new_frame)
        if not success:
            continue

        # update the shared frame
        with lock:
            frame = buffer.tobytes()
            frame_number += 1


def generate_frames():
    """
    send the shared camera frames to a connected laptop
    both laptops use the same camera capture
    """
    last_frame_number = -1

    while True:
        # get the most recent frame
        with lock:
            current_frame = frame
            current_number = frame_number

        if current_frame is None:
            threading.Event().wait(0.01)
            continue

        # only send when there is a new frame
        if current_number == last_frame_number:
            threading.Event().wait(0.01)
            continue

        last_frame_number = current_number

        yield (
            b"--frame\r\n"
            b"Content-Type: image/jpeg\r\n\r\n"
            + current_frame
            + b"\r\n"
        )


@app.route("/video")
def video():
    return Response(
        generate_frames(),
        mimetype="multipart/x-mixed-replace; boundary=frame"
    )

@app.route("/start", methods=["POST"])
def start_game():
    """
    start the shared game timer
    """
    global game_start

    with timer_lock:
        if game_start is not None:
            return jsonify({"message": "Game already started"}), 409
        game_start = time.monotonic()

    return jsonify({"message": "Game started"})

@app.route("/timer")
def get_timer():
    """
    return the current game status and remaining time for the game
    """
    with timer_lock:
        if game_start is None:
            return jsonify({
                "running": False,
                "remaining": GAME_DURATION,
                "finished": False
            })
        elapsed = time.monotonic() - game_start
        remaining = max(0, GAME_DURATION - elapsed)
        return jsonify({
            "running": remaining > 0,
            "remaining": remaining,
            "finished": remaining <= 0
        })

    
@app.route("/reset", methods=["POST"])
def reset_game():
    """
    reset the timer for another game
    """
    global game_start

    with timer_lock:
        game_start = None

    return jsonify({"message": "Game reset"})


if __name__ == "__main__":
    # start one thread to capture frames from the camera
    camera_thread = threading.Thread(target=capture_frames, daemon=True)
    camera_thread.start()

    # run the server on the lab computer
    app.run(host="127.0.0.1", port=8000, threaded=True, debug=False)

    cap.release()
