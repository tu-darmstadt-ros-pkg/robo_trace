#!/usr/bin/env python
"""Verify a RoboTrace recording and its replay (ROS Melodic, Python 2).

Phase 1 (while recording): subscribe with rospy.AnyMsg to the recorded topics and keep the raw
serialized bytes of every message, in arrival order.
Phase 2 (after the recorder stopped, i.e. the --done file exists), for every topic:
  * stored documents vs. published / received messages,
  * every document carries a SHA-256 chain hash (32 B) and an RSA signature,
  * the hash chain recomputed independently: h_0 = initial_hash from the topic metadata,
    h_i = SHA256(raw_i || h_{i-1}) over the raw ROS bytes,
  * for the image topic, the stored pixel data differs from the plaintext (partial encryption),
  * pipeline processing time egress - ingress (metadata.stamps, microseconds).
Phase 3: run `rosrun robo_trace play`, receive /replay/<topic> and check that every replayed
message is byte-identical to an original one (decryption + unmarshalling round trip).
Prints a per-topic table and "[demo] RESULT: PASS" or "[demo] RESULT: FAIL".
"""
import argparse
import hashlib
import json
import os
import subprocess
import sys

import pymongo
import rospy

IMAGE_TOPIC = "/camera/image_raw"
REPLAY_PREFIX = "/replay"
MIN_STORED_FRACTION = 0.95


def percentile(values, q):
    if not values:
        return float("nan")
    s = sorted(values)
    k = min(len(s) - 1, max(0, int(round(q / 100.0 * (len(s) - 1)))))
    return s[k]


class RawCollector(object):
    def __init__(self, topics, prefix=""):
        self.raw = dict((t, []) for t in topics)
        self.subs = [rospy.Subscriber(prefix + t, rospy.AnyMsg, self.make_cb(t), queue_size=100000)
                     for t in topics]

    def make_cb(self, topic):
        def cb(msg):
            self.raw[topic].append(bytes(msg._buff))
        return cb

    def close(self):
        for s in self.subs:
            s.unregister()


def verify_chain(initial_hash, docs, raw):
    """Walk the stored documents in time order and match each one against the raw stream."""
    prev = bytes(initial_hash)
    j = 0
    verified = 0
    for doc in docs:
        expected = bytes(doc["metadata"].get("hash", b""))
        found = False
        for k in range(j, min(j + 50, len(raw))):
            if hashlib.sha256(raw[k] + prev).digest() == expected:
                j = k + 1
                found = True
                break
        if not found:
            break
        verified += 1
        prev = expected
    return verified


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--db", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--counts", required=True)
    parser.add_argument("--done", required=True)
    parser.add_argument("--topics", nargs="+", required=True)
    parser.add_argument("--replay-timeout", type=float, default=90.0)
    args = parser.parse_args(rospy.myargv()[1:])

    rospy.init_node("robo_trace_demo_checker", anonymous=True)
    live = RawCollector(args.topics)
    while not os.path.exists(args.done) and not rospy.is_shutdown():
        rospy.sleep(0.2)
    live.close()

    with open(args.counts) as f:
        published = json.load(f)

    client = pymongo.MongoClient("localhost", 27017, serverSelectionTimeoutMS=5000)
    db = client[args.db]
    meta = dict((d["topic"], d) for d in db["__metadata__"].find())
    ok = True
    summary = {}
    print("[demo] collections: %s" % sorted(db.list_collection_names()))

    for topic in args.topics:
        if topic not in meta:
            print("[demo] %s: no metadata entry -> FAIL" % topic)
            ok = False
            continue
        m = meta[topic]
        docs = list(db[m.get("collection", topic)].find().sort("metadata.time", pymongo.ASCENDING))
        raw = live.raw[topic]
        n_pub = published.get(topic, 0)
        hashed = sum(1 for d in docs if len(bytes(d["metadata"].get("hash", b""))) == 32)
        signed = sum(1 for d in docs if len(bytes(d["metadata"].get("sig", b""))) > 0)
        chain = verify_chain(m.get("initial_hash", b""), docs, raw) if "initial_hash" in m else 0
        proc = [(d["metadata"]["stamps"]["egress"] - d["metadata"]["stamps"]["ingress"]) / 1000.0
                for d in docs if "stamps" in d["metadata"]]
        info = {
            "published": n_pub, "received_by_checker": len(raw), "stored": len(docs),
            "hashed": hashed, "signed": signed, "chain_verified": chain,
            "proc_ms_median": percentile(proc, 50), "proc_ms_p95": percentile(proc, 95),
            "proc_ms_mean": sum(proc) / len(proc) if proc else float("nan"),
            "stored_bytes": db.command("collstats", m.get("collection", topic)).get("size", 0),
        }
        if docs and topic == IMAGE_TOPIC:
            stored = docs[0]["message"].get("data")
            plain = raw[0][-(640 * 480 * 3):] if raw else b""
            # AES-256-CBC of the serialized field (4-byte length + pixels) plus padding.
            info["image_data_stored_bytes"] = len(bytes(stored)) if stored is not None else 0
            info["image_data_plain_bytes"] = len(plain)
            info["image_data_encrypted"] = stored is not None and bytes(stored) != plain \
                and info["image_data_stored_bytes"] >= len(plain)
            if not info["image_data_encrypted"]:
                ok = False
        if n_pub == 0 or len(docs) < MIN_STORED_FRACTION * n_pub or hashed != len(docs) \
                or signed != len(docs) or chain != len(docs):
            ok = False
        summary[topic] = info

    # Phase 3: replay. The player looks up each topic's collection under the key "collection"
    # of the metadata document, which the recorder never writes (the collection is named after
    # the topic); add it, otherwise `play` aborts with "cannot get utf8 from an uninitialized element".
    for topic, m in meta.items():
        if "collection" not in m:
            db["__metadata__"].update_one({"_id": m["_id"]}, {"$set": {"collection": topic}})
    replay = RawCollector(args.topics, REPLAY_PREFIX)
    rospy.sleep(1.0)
    log = open(os.path.join(args.out, "play.log"), "w")
    player = subprocess.Popen(["rosrun", "robo_trace", "play", "--db_name", args.db,
                               "--prefix", REPLAY_PREFIX, "--queue", "1000"],
                              stdout=log, stderr=subprocess.STDOUT)
    start = rospy.get_time()
    while not rospy.is_shutdown() and rospy.get_time() - start < args.replay_timeout:
        if all(len(replay.raw[t]) >= summary.get(t, {}).get("stored", 0) for t in args.topics):
            break
        rospy.sleep(0.5)
    rospy.sleep(1.0)
    player.terminate()
    try:
        player.wait()
    finally:
        log.close()
    replay.close()

    for topic in args.topics:
        if topic not in summary:
            continue
        originals = set(hashlib.sha256(r).digest() for r in live.raw[topic])
        replayed = replay.raw[topic]
        identical = sum(1 for r in replayed if hashlib.sha256(r).digest() in originals)
        summary[topic]["replayed"] = len(replayed)
        if replayed and identical != len(replayed) and live.raw[topic]:
            a, b = live.raw[topic][0], replayed[0]
            diff = next((k for k in range(min(len(a), len(b))) if a[k] != b[k]), min(len(a), len(b)))
            print("[demo] %s: first replayed message differs: %d vs %d bytes, first difference at byte %d"
                  % (topic, len(b), len(a), diff))
        summary[topic]["replayed_identical"] = identical
        if len(replayed) < MIN_STORED_FRACTION * summary[topic]["stored"] or identical != len(replayed):
            ok = False

    print("[demo] %-18s %5s %5s %6s %6s %6s %6s %8s %8s %8s %6s %6s" % (
        "topic", "pub", "recv", "stored", "hashed", "signed", "chain", "med_ms", "mean_ms", "p95_ms",
        "replay", "ident"))
    for topic in args.topics:
        i = summary.get(topic)
        if i is None:
            continue
        print("[demo] %-18s %5d %5d %6d %6d %6d %6d %8.2f %8.2f %8.2f %6d %6d" % (
            topic, i["published"], i["received_by_checker"], i["stored"], i["hashed"], i["signed"],
            i["chain_verified"], i["proc_ms_median"], i["proc_ms_mean"], i["proc_ms_p95"],
            i.get("replayed", 0), i.get("replayed_identical", 0)))
    if IMAGE_TOPIC in summary:
        i = summary[IMAGE_TOPIC]
        print("[demo] image data: %d plaintext bytes -> %d stored bytes, encrypted: %s" % (
            i.get("image_data_plain_bytes", 0), i.get("image_data_stored_bytes", 0), i.get("image_data_encrypted")))
    with open(os.path.join(args.out, "summary.json"), "w") as f:
        json.dump(summary, f, indent=1, sort_keys=True)
    print("[demo] summary written to %s" % os.path.join(args.out, "summary.json"))
    print("[demo] RESULT: %s" % ("PASS" if ok else "FAIL"))
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
