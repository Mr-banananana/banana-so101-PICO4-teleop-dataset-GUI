"""Single source of truth for the ACT observation schema.

Both the recorder and the dataset manager import from here so
a created dataset and a recorded frame can never drift apart. Keep this module
dependency-free (no torch / opencv / lerobot imports).
"""

OBS_SIZE = 480                      # prepare_frame always outputs square 480x480
IMAGE_KEY = "observation.images.cam_front"
STATE_NAMES = (
    "shoulder_pan", "shoulder_lift", "elbow_flex",
    "wrist_flex", "wrist_roll", "gripper",
)

# LeRobot's SO101 driver only reads action keys ending in ``.pos``
# (see lerobot/robots/so101_follower/...: ``key.removesuffix(".pos")``).
# Writing the canonical names here means official ``lerobot-replay`` works
# on our data with no adapter at all.
ACTION_NAMES = tuple(f"{n}.pos" for n in STATE_NAMES)
STATE_FEATURE_NAMES = tuple(f"{n}.pos" for n in STATE_NAMES)


def act_features(obs_size=OBS_SIZE):
    """Feature dict accepted by LeRobotDataset.create (v2.1 and v3.x)."""
    return {
        IMAGE_KEY: {
            "dtype": "video", "shape": (obs_size, obs_size, 3),
            "names": ["height", "width", "channels"],
        },
        "observation.state": {
            "dtype": "float32", "shape": (len(STATE_FEATURE_NAMES),),
            "names": list(STATE_FEATURE_NAMES),
        },
        "action": {
            "dtype": "float32", "shape": (len(ACTION_NAMES),),
            "names": list(ACTION_NAMES),
        },
    }


def feature_mismatch(info_features, obs_size=OBS_SIZE):
    """Return human-readable differences between a dataset schema and ours.

    An empty list means the dataset is safe to keep recording into. Shapes come
    back from JSON as lists while ours are tuples, so both are normalized.
    """
    expected = act_features(obs_size)
    problems = []
    for key, want in expected.items():
        got = (info_features or {}).get(key)
        if got is None:
            problems.append(f"缺少 {key}")
            continue
        if got.get("dtype") != want["dtype"]:
            problems.append(f"{key} dtype {got.get('dtype')} != {want['dtype']}")
        got_shape = tuple(got.get("shape") or ())
        if got_shape != tuple(want["shape"]):
            problems.append(f"{key} shape {got_shape} != {tuple(want['shape'])}")
    for key in (info_features or {}):
        if key not in expected and "." in key and key.startswith("observation.images."):
            problems.append(f"多出相机 {key}（本项目只用一个前置相机）")
    return problems
