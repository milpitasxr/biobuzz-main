{
  "startPoint": {
    "x": 55,
    "y": 9,
    "headingDeg": 90,
    "locked": false
  },
  "lines": [
    {
      "id": "rtpp-01",
      "kind": "atomic",
      "name": "Preload launch",
      "color": "#ffc516",
      "locked": false,
      "endPoint": {
        "x": 55,
        "y": 20.5
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 90,
        "endDeg": 85
      },
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "id": "rtpp-02",
      "kind": "atomic",
      "name": "Garden pickup",
      "color": "#4ade80",
      "locked": false,
      "endPoint": {
        "x": 8.5,
        "y": 11
      },
      "controlPoints": [
        {
          "x": 30,
          "y": 21
        },
        {
          "x": 8.5,
          "y": 26
        }
      ],
      "heading": {
        "type": "piecewise",
        "piecewiseHeading": {
          "segments": [
            {
              "startProgress": 0,
              "endProgress": 0.7,
              "reversed": false,
              "continueFromPrevious": false,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 85,
                "endDeg": 270
              }
            },
            {
              "startProgress": 0.7,
              "endProgress": 1,
              "reversed": false,
              "continueFromPrevious": false,
              "interpolationType": "constant",
              "parameters": {
                "degrees": 270
              }
            }
          ]
        }
      },
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "id": "rtpp-03",
      "kind": "atomic",
      "name": "Garden to second launch",
      "color": "#60a5fa",
      "locked": false,
      "endPoint": {
        "x": 55,
        "y": 121
      },
      "controlPoints": [
        {
          "x": 34,
          "y": 34
        },
        {
          "x": 42,
          "y": 78
        },
        {
          "x": 5,
          "y": 123
        }
      ],
      "heading": {
        "type": "linear",
        "startDeg": 270,
        "endDeg": 275
      },
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "id": "rtpp-04",
      "kind": "atomic",
      "name": "To second flower",
      "color": "#f472b6",
      "locked": false,
      "endPoint": {
        "x": 47.2,
        "y": 114
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 275,
        "endDeg": 90
      },
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "id": "rtpp-05",
      "kind": "atomic",
      "name": "Intake second flower",
      "color": "#4ade80",
      "locked": false,
      "endPoint": {
        "x": 47.2,
        "y": 121.5
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 90
      },
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "id": "rtpp-06",
      "kind": "atomic",
      "name": "Back off second flower",
      "color": "#a78bfa",
      "locked": false,
      "endPoint": {
        "x": 47.2,
        "y": 114
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 90
      },
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "id": "rtpp-07",
      "kind": "atomic",
      "name": "Back to second launch",
      "color": "#60a5fa",
      "locked": false,
      "endPoint": {
        "x": 55,
        "y": 121
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 90,
        "endDeg": 275
      },
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "id": "rtpp-08",
      "kind": "atomic",
      "name": "To alliance flower",
      "color": "#f59e0b",
      "locked": false,
      "endPoint": {
        "x": 28,
        "y": 47.2
      },
      "controlPoints": [
        {
          "x": 1,
          "y": 115
        },
        {
          "x": 50,
          "y": 85
        },
        {
          "x": 19,
          "y": 53
        }
      ],
      "heading": {
        "type": "piecewise",
        "piecewiseHeading": {
          "segments": [
            {
              "startProgress": 0,
              "endProgress": 0.72,
              "reversed": false,
              "continueFromPrevious": false,
              "interpolationType": "constant",
              "parameters": {
                "degrees": 275
              }
            },
            {
              "startProgress": 0.72,
              "endProgress": 1,
              "reversed": false,
              "continueFromPrevious": false,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 275,
                "endDeg": 180
              }
            }
          ]
        }
      },
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "id": "rtpp-09",
      "kind": "atomic",
      "name": "Intake alliance flower",
      "color": "#4ade80",
      "locked": false,
      "endPoint": {
        "x": 20,
        "y": 47.2
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 180
      },
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "id": "rtpp-fs-a",
      "kind": "atomic",
      "name": "Back off alliance flower",
      "color": "#4ade80",
      "locked": false,
      "endPoint": {
        "x": 28,
        "y": 47.2
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 180
      },
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "id": "rtpp-fs-b",
      "kind": "atomic",
      "name": "Alliance flower to second launch",
      "color": "#60a5fa",
      "locked": false,
      "endPoint": {
        "x": 55,
        "y": 121
      },
      "controlPoints": [
        {
          "x": 19,
          "y": 53
        },
        {
          "x": 50,
          "y": 85
        },
        {
          "x": 1,
          "y": 115
        }
      ],
      "heading": {
        "type": "piecewise",
        "piecewiseHeading": {
          "segments": [
            {
              "startProgress": 0,
              "endProgress": 0.28,
              "reversed": false,
              "continueFromPrevious": false,
              "interpolationType": "linear",
              "parameters": {
                "startDeg": 180,
                "endDeg": 275
              }
            },
            {
              "startProgress": 0.28,
              "endProgress": 1,
              "reversed": false,
              "continueFromPrevious": false,
              "interpolationType": "constant",
              "parameters": {
                "degrees": 275
              }
            }
          ]
        }
      },
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "id": "rtpp-2t-a",
      "kind": "atomic",
      "name": "Down the hive's left side",
      "color": "#f59e0b",
      "locked": false,
      "endPoint": {
        "x": 30,
        "y": 62
      },
      "controlPoints": [
        {
          "x": 30,
          "y": 124
        },
        {
          "x": 30,
          "y": 110
        }
      ],
      "heading": {
        "type": "linear",
        "startDeg": 275,
        "endDeg": 270
      },
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "id": "rtpp-2t-b",
      "kind": "atomic",
      "name": "Across to push line",
      "color": "#a3a3a3",
      "locked": false,
      "endPoint": {
        "x": 11,
        "y": 65
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 270
      },
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "id": "rtpp-12",
      "kind": "atomic",
      "name": "Push partner and park",
      "color": "#ef4444",
      "locked": false,
      "endPoint": {
        "x": 11,
        "y": 92
      },
      "controlPoints": [],
      "heading": {
        "type": "constant",
        "degrees": 270
      },
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    }
  ],
  "shapes": [
    {
      "id": "biobuzz-red-hive",
      "name": "Red HIVE",
      "vertices": [
        {
          "x": 46,
          "y": 50
        },
        {
          "x": 48.6,
          "y": 50
        },
        {
          "x": 48.6,
          "y": 91.4
        },
        {
          "x": 46,
          "y": 91.4
        }
      ],
      "color": "#dc2626",
      "fillColor": "#ff6b6b"
    },
    {
      "id": "biobuzz-blue-hive",
      "name": "Blue HIVE",
      "vertices": [
        {
          "x": 96.5,
          "y": 91.4
        },
        {
          "x": 93.9,
          "y": 91.4
        },
        {
          "x": 93.9,
          "y": 50
        },
        {
          "x": 96.5,
          "y": 50
        }
      ],
      "color": "#2563eb",
      "fillColor": "#60a5fa"
    },
    {
      "id": "biobuzz-flower-top",
      "name": "Scoring-Side FLOWER",
      "vertices": [
        {
          "x": 43.4,
          "y": 141.5
        },
        {
          "x": 50.1,
          "y": 141.5
        },
        {
          "x": 50.1,
          "y": 139.4
        },
        {
          "x": 46.75,
          "y": 137.7
        },
        {
          "x": 43.4,
          "y": 139.4
        }
      ],
      "color": "#dc2626",
      "fillColor": "#ff6b6b"
    },
    {
      "id": "biobuzz-flower-right",
      "name": "Blue Alliance FLOWER",
      "vertices": [
        {
          "x": 141.5,
          "y": 98.1
        },
        {
          "x": 139.4,
          "y": 98.1
        },
        {
          "x": 137.7,
          "y": 94.75
        },
        {
          "x": 139.4,
          "y": 91.4
        },
        {
          "x": 141.5,
          "y": 91.4
        }
      ],
      "color": "#2563eb",
      "fillColor": "#60a5fa"
    },
    {
      "id": "biobuzz-flower-bottom",
      "name": "Audience-Side FLOWER",
      "vertices": [
        {
          "x": 91.15,
          "y": 0
        },
        {
          "x": 97.8,
          "y": 0
        },
        {
          "x": 97.8,
          "y": 2.1
        },
        {
          "x": 94.5,
          "y": 3.8
        },
        {
          "x": 91.15,
          "y": 2.1
        }
      ],
      "color": "#2563eb",
      "fillColor": "#60a5fa"
    },
    {
      "id": "biobuzz-flower-left",
      "name": "Red Alliance FLOWER",
      "vertices": [
        {
          "x": 0,
          "y": 50.35
        },
        {
          "x": 2.1,
          "y": 50.35
        },
        {
          "x": 3.8,
          "y": 47
        },
        {
          "x": 2.1,
          "y": 43.65
        },
        {
          "x": 0,
          "y": 43.65
        }
      ],
      "color": "#dc2626",
      "fillColor": "#ff6b6b"
    },
    {
      "id": "partner-robot",
      "name": "Partner robot (assumed, gets pushed)",
      "vertices": [
        {
          "x": 0,
          "y": 76
        },
        {
          "x": 18,
          "y": 76
        },
        {
          "x": 18,
          "y": 94
        },
        {
          "x": 0,
          "y": 94
        }
      ],
      "color": "#a3a3a3",
      "fillColor": "#d4d4d4"
    }
  ],
  "sequence": [
    {
      "kind": "path",
      "lineId": "rtpp-01"
    },
    {
      "kind": "wait",
      "id": "w1",
      "name": "Launch 1: feed preloads (lights blue)",
      "durationMs": 2000
    },
    {
      "kind": "path",
      "lineId": "rtpp-02"
    },
    {
      "kind": "wait",
      "id": "w2",
      "name": "Intake wait (lights green)",
      "durationMs": 800
    },
    {
      "kind": "path",
      "lineId": "rtpp-03"
    },
    {
      "kind": "wait",
      "id": "w3",
      "name": "Launch 2: feed (lights blue)",
      "durationMs": 2000
    },
    {
      "kind": "path",
      "lineId": "rtpp-04"
    },
    {
      "kind": "path",
      "lineId": "rtpp-05"
    },
    {
      "kind": "wait",
      "id": "w4",
      "name": "Intake wait (lights green)",
      "durationMs": 800
    },
    {
      "kind": "path",
      "lineId": "rtpp-06"
    },
    {
      "kind": "path",
      "lineId": "rtpp-07"
    },
    {
      "kind": "wait",
      "id": "w5",
      "name": "Launch 3: feed (lights blue)",
      "durationMs": 2000
    },
    {
      "kind": "path",
      "lineId": "rtpp-08"
    },
    {
      "kind": "path",
      "lineId": "rtpp-09"
    },
    {
      "kind": "wait",
      "id": "w6",
      "name": "Intake wait (lights green)",
      "durationMs": 800
    },
    {
      "kind": "path",
      "lineId": "rtpp-fs-a"
    },
    {
      "kind": "path",
      "lineId": "rtpp-fs-b"
    },
    {
      "kind": "wait",
      "id": "w-fs",
      "name": "Launch 4: same cell as 2-3, failsafe (lights blue)",
      "durationMs": 2000
    },
    {
      "kind": "path",
      "lineId": "rtpp-2t-a"
    },
    {
      "kind": "path",
      "lineId": "rtpp-2t-b"
    },
    {
      "kind": "path",
      "lineId": "rtpp-12"
    }
  ],
  "fieldPoints": [],
  "activePaths": [],
  "settings": {
    "xVelocity": 75,
    "yVelocity": 65,
    "aVelocity": 3.141592653589793,
    "kFriction": 0.1,
    "rWidth": 16,
    "rHeight": 16,
    "safetyMargin": 1,
    "maxAcceleration": 60,
    "maxDeceleration": 60,
    "fieldMap": "biobuzz.webp"
  },
  "version": "1.5.0",
  "timestamp": "2026-12-02T00:00:00.000Z"
}