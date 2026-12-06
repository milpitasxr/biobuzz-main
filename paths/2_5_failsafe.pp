{
  "startPoint": {
    "x": 55,
    "y": 9,
    "headingDeg": 90,
    "locked": false
  },
  "lines": [
    {
      "id": "p01",
      "kind": "atomic",
      "name": "Preload launch (6 fwd, 4 right)",
      "color": "#ffc516",
      "locked": false,
      "endPoint": {
        "x": 59,
        "y": 15
      },
      "controlPoints": [],
      "heading": {
        "type": "linear",
        "startDeg": 90,
        "endDeg": 90
      },
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "id": "p02",
      "kind": "atomic",
      "name": "Garden pickup (into the wall)",
      "color": "#f28e2b",
      "locked": false,
      "endPoint": {
        "x": 8.5,
        "y": 10.5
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
              "interpolationType": "linear",
              "reversed": false,
              "parameters": {
                "startDeg": 85,
                "endDeg": 270
              }
            },
            {
              "startProgress": 0.7,
              "endProgress": 1,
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
      "id": "p03",
      "kind": "atomic",
      "name": "Garden to second launch",
      "color": "#e15759",
      "locked": false,
      "endPoint": {
        "x": 56,
        "y": 126.5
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
        "endDeg": 274
      },
      "waitBeforeMs": 0,
      "waitAfterMs": 0,
      "waitBeforeName": "",
      "waitAfterName": ""
    },
    {
      "id": "p04",
      "kind": "atomic",
      "name": "To back flower (scraper drops)",
      "color": "#f472b6",
      "locked": false,
      "endPoint": {
        "x": 46.75,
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
      "id": "p05",
      "kind": "atomic",
      "name": "Into back flower (40% speed)",
      "color": "#b07aa1",
      "locked": false,
      "endPoint": {
        "x": 46.75,
        "y": 127.5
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
      "id": "p06",
      "kind": "atomic",
      "name": "Back off back flower",
      "color": "#76b7b2",
      "locked": false,
      "endPoint": {
        "x": 46.75,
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
      "id": "p07",
      "kind": "atomic",
      "name": "Back to second launch",
      "color": "#59a14f",
      "locked": false,
      "endPoint": {
        "x": 56,
        "y": 126.5
      },
      "controlPoints": [],
      "heading": {
        "type": "piecewise",
        "piecewiseHeading": {
          "segments": [
            {
              "startProgress": 0,
              "endProgress": 0.8,
              "interpolationType": "linear",
              "reversed": false,
              "parameters": {
                "startDeg": 90,
                "endDeg": 275
              }
            },
            {
              "startProgress": 0.8,
              "endProgress": 1,
              "interpolationType": "linear",
              "reversed": false,
              "parameters": {
                "startDeg": 275,
                "endDeg": 274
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
      "id": "p08",
      "kind": "atomic",
      "name": "To alliance flower (scraper drops)",
      "color": "#4e79a7",
      "locked": false,
      "endPoint": {
        "x": 28,
        "y": 47.0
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
              "interpolationType": "constant",
              "parameters": {
                "degrees": 270
              }
            },
            {
              "startProgress": 0.72,
              "endProgress": 1,
              "interpolationType": "linear",
              "reversed": false,
              "parameters": {
                "startDeg": 270,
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
      "id": "p09",
      "kind": "atomic",
      "name": "Into alliance flower",
      "color": "#9c755f",
      "locked": false,
      "endPoint": {
        "x": 17,
        "y": 47.0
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
      "id": "p10",
      "kind": "atomic",
      "name": "Back off alliance flower",
      "color": "#bab0ac",
      "locked": false,
      "endPoint": {
        "x": 28,
        "y": 47.0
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
      "id": "p11",
      "kind": "atomic",
      "name": "Alliance flower to second launch",
      "color": "#edc948",
      "locked": false,
      "endPoint": {
        "x": 56,
        "y": 126.5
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
              "interpolationType": "linear",
              "reversed": false,
              "parameters": {
                "startDeg": 180,
                "endDeg": 274
              }
            },
            {
              "startProgress": 0.28,
              "endProgress": 1,
              "interpolationType": "constant",
              "parameters": {
                "degrees": 274
              }
            }
          ]
        }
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
      "name": "Partner robot (assumed position)",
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
    },
    {
      "id": "loading-zone-guess",
      "name": "Red LOADING ZONE (red tape on the field map)",
      "vertices": [
        {
          "x": 0,
          "y": 95.4
        },
        {
          "x": 11.3,
          "y": 95.4
        },
        {
          "x": 11.3,
          "y": 119.2
        },
        {
          "x": 0,
          "y": 119.2
        }
      ],
      "color": "#16a34a",
      "fillColor": "#bbf7d0"
    }
  ],
  "sequence": [
    {
      "kind": "path",
      "lineId": "p01"
    },
    {
      "kind": "wait",
      "id": "w1",
      "name": "Launch 1: 0.5 s settle + 2 s feed (tip 1)",
      "durationMs": 2500
    },
    {
      "kind": "path",
      "lineId": "p02"
    },
    {
      "kind": "wait",
      "id": "w2",
      "name": "Garden: 0.8 s intake, pushing the wall",
      "durationMs": 800
    },
    {
      "kind": "path",
      "lineId": "p03"
    },
    {
      "kind": "wait",
      "id": "w3",
      "name": "Launch 2: 0.5 s settle + 2 s feed",
      "durationMs": 2500
    },
    {
      "kind": "path",
      "lineId": "p04"
    },
    {
      "kind": "path",
      "lineId": "p05"
    },
    {
      "kind": "wait",
      "id": "w5",
      "name": "Back flower: 3 wiggles (1.5 s) + 0.3 s pushed in",
      "durationMs": 1800
    },
    {
      "kind": "path",
      "lineId": "p06"
    },
    {
      "kind": "path",
      "lineId": "p07"
    },
    {
      "kind": "wait",
      "id": "w7",
      "name": "Launch 3: 0.5 s settle + 2 s feed (tip 2)",
      "durationMs": 2500
    },
    {
      "kind": "path",
      "lineId": "p08"
    },
    {
      "kind": "path",
      "lineId": "p09"
    },
    {
      "kind": "wait",
      "id": "w9",
      "name": "Alliance flower: 2 wiggles (1.0 s)",
      "durationMs": 1000
    },
    {
      "kind": "path",
      "lineId": "p10"
    },
    {
      "kind": "path",
      "lineId": "p11"
    },
    {
      "kind": "wait",
      "id": "w11",
      "name": "Launch 4: 0.5 s settle + 2 s feed (failsafe)",
      "durationMs": 2500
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
    "rHeight": 18,
    "safetyMargin": 1,
    "maxAcceleration": 60,
    "maxDeceleration": 60,
    "fieldMap": "biobuzz.webp"
  },
  "version": "1.5.0",
  "timestamp": "2026-12-06T09:05:48.104693Z"
}