#!/usr/bin/env python3
"""
Simple web app for viewing the ESP32-CAM stream in a browser.
"""

import os

from flask import Flask, render_template, request


DEFAULT_STREAM_URL = os.getenv("ESP32_STREAM_URL", "http://192.168.1.50/stream")

app = Flask(__name__)


@app.get("/")
def index():
    stream_url = request.args.get("stream_url", DEFAULT_STREAM_URL).strip()
    return render_template("index.html", stream_url=stream_url)


if __name__ == "__main__":
    app.run(host="0.0.0.0", port=5000, debug=False)
