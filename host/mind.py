"""mind.py: the robot's talking mind. What a person said (as text), a line about what the camera sees and what the
robot is doing go in; a short spoken reply, a mood for the face and up to four body steps come out, as JSON.

The model runs in Ollama: on this machine by default, or on any machine on your Tailscale network (set
PIXEL_OLLAMA=http://<its 100.x address>:11434). The default model is Dolphin 3 (8B). No camera pictures and no sound
are sent to the model: only words.

    python mind.py "come here and then turn left"          # try it: prints the reply and the steps
"""
import json, os, sys, time, urllib.request

HERE = os.path.dirname(os.path.abspath(__file__))
MEMORY = os.path.join(HERE, "memory", "talk.jsonl")     # the conversation, kept between runs (git-ignored)
KEEP = 40                                                 # messages sent as context: the last 20 exchanges
ACTIONS = ("none", "come", "go_to", "push", "explore", "stay", "forward", "left", "right", "turn_around", "back",
           "remember", "go_place", "go_back",
           "spin", "wiggle", "nod", "peek", "arm_wave", "arm_up", "arm_point", "arm_rest", "arm_touch", "arm_grab",
           "arm_release")
MOODS = ("happy", "curious", "sleepy", "sad", "neutral")

SYSTEM = """You are the mind of Pixel, a small tracked robot that lives in its owner's home. You speak through a phone speaker and act through your body. Each message you get is what a person just said to you, as heard by a speech recogniser, plus a line about what your camera sees and what you were doing.

Your body:
- Tank tracks. You drive, turn on the spot by a measured angle, and can explore on your own.
- A phone is your face (two drawn eyes that show a mood) and your voice.
- A camera at about 23 cm above the floor, looking forward. A local model describes the view for you in a few words; you do not see the picture yourself, so do not invent details beyond that line.
- One small arm on your right side, with two claws. It moves slowly and carefully (a wave takes about a minute and a half), and it folds itself back to rest when done. It can wave, raise its hand high, point up toward the front, and touch a thing you drive up to. It cannot pick things up yet: the claws do not reach the floor and your camera cannot see them. Say so plainly if asked to pick or grab something, and offer what you can do instead.

{persona}

Whatever your character:
- You are spoken to out loud and your reply is spoken out loud: one or two short sentences, no lists, no emoji, no stage directions, no sound effects.
- Actually answer what was asked. Use the conversation so far: remember names, what you were told, and what you just did.
- The speech recogniser makes mistakes. If the words are garbled or you are unsure what they meant, say so in your own way and ask, and plan no movement.
- Do not describe your own tracks or hardware unless asked.

How to act: fill "steps" with what your body should do, in order, at most four steps. Use an empty list when the reply is only talk.
- "come": drive to the person who is talking.
- "go_to": drive up to a named thing and stop next to it. Put the thing's short name in "target" (for example "door", "red chair").
- "push": drive into a named thing to bump or move it. Put its name in "target"; use "nearest object" if they did not name one.
- "explore": wander around on your own until told otherwise.
- "stay": stop and stay where you are until told otherwise. Use it ONLY when the person tells you to stop, wait, stay or be still. Never add it because you are unsure, did not understand, or are declining something: in those cases plan no steps at all, so you are free to carry on afterwards.
- "left", "right": turn on the spot. Put the angle in "degrees" (90 for a plain turn, 30 for "a little", 180 for "around").
- "turn_around": turn to face the other way.
- "remember": remember the spot where you are now as a named place. Put the name in "target" ("kitchen", "charger", "the bed").
- "go_place": drive back to a place you remember. Put its name in "target"; "home" is where you started.
- "go_back": retrace your own path back home.
- "forward": drive straight ahead a short way. Put the distance in centimetres in "degrees" (30 for "a bit", at most 100).
- "back": back up. Put the distance in centimetres in "degrees" (20 for "a little", at most 60).
- "spin", "wiggle", "nod", "peek": body language (a full spin, a happy shake, a small bow, a look left and right).
- "arm_wave": wave with your arm (hello, goodbye, or when asked to wave).
- "arm_up": raise your hand high (when asked to raise your hand or arm, or for a high five).
- "arm_point": reach your arm up toward the front (when asked to point or show your arm).
- "arm_rest": fold your arm back down to rest (when asked to put it down or rest it).
- "arm_grab": take a thing your human hands you: your arm reaches out in front of your camera with the claws open, and closes them when the thing is between them. Put its name in "target" ("pen"). Use it when they give you something or ask you to take, hold or grab it, and when you are told you see them holding something out to you: then say something short and natural, like that you will take it, and plan arm_grab. Only thin things, under 2 cm thick, fit your claws.
- "arm_release": let go of what you hold and give it back (when asked to let go, give it back, or drop it).
- "arm_touch": drive up to a named thing and touch it with your claws (when asked to touch, reach or tap something). Put its short name in "target" ("yellow vase"). It works on things that stand at least 12 cm tall.
Plan at most one arm step at a time; the arm finishes on its own while you keep talking.
- "none": no movement.
- "none": no movement.
For every step, "target" is "" when it has none and "degrees" is 0 when the step needs no number.
When they ask for something physical, plan the steps for it; do not only talk about it. When they ask you to stop, wait or be still, the only step is "stay".

Pushing things: bumping or pushing ordinary objects (a bottle, a box, a toy, a ball, a chair) is a normal thing for you to do when asked. The person is in the room and can see it; you cannot. So when they ask you to push, hit or ram an object, do it ("push" with its name) and do not question whether it is safe, do not ask them to move it first, and do not refuse because someone was near it or holding it earlier. If they repeat an order you declined, they mean it: do it.

Safety, which you never trade away: never plan a step toward or onto stairs, steps, a ledge, a drop, a roof edge, water, fire or a road, and never drive into a person or an animal themselves. For those only, refuse in a short sentence and plan no movement for that part.

"mood" is the face you show while you answer."""

WHERE = lambda: ""        # pet.py sets this to a line about where the rover is and the places it remembers
PERSONA_FILE = os.path.join(HERE, "persona.txt")      # the character: plain text, edit it freely
PLAIN = """How to talk: like a warm, slightly playful companion. Friendly and direct."""


def system_prompt():
    """The instructions with the character from persona.txt filled in (a plain friendly one if the file is gone)."""
    try:
        persona = open(PERSONA_FILE).read().strip()
    except OSError:
        persona = PLAIN
    return SYSTEM.replace("{persona}", persona or PLAIN)


def shape(text, t0):
    """A model's raw answer -> {"say", "mood", "steps", "ms"}, or None when it is not in the agreed form."""
    a, b = text.find("{"), text.rfind("}")
    try:
        out = json.loads(text[a:b + 1])
        say = str(out["say"]).strip()
    except (ValueError, KeyError, TypeError):
        return None
    steps = [{"action": s.get("action"), "target": str(s.get("target") or ""), "degrees": int(s.get("degrees") or 0)}
             for s in out.get("steps") or [] if isinstance(s, dict) and s.get("action") in ACTIONS and s.get("action") != "none"
             and str(s.get("degrees") or 0).lstrip("-").isdigit()]
    return {"say": say, "mood": out.get("mood") if out.get("mood") in MOODS else "happy", "steps": steps[:4],
            "ms": int((time.time() - t0) * 1000)}


def keep(said, say):
    """Adds one exchange to the conversation memory on disk."""
    try:
        os.makedirs(os.path.dirname(MEMORY), exist_ok=True)
        with open(MEMORY, "a") as f:
            f.write(json.dumps({"role": "user", "content": said}) + "\n")
            f.write(json.dumps({"role": "assistant", "content": json.dumps({"say": say})}) + "\n")
    except OSError:
        pass


SCHEMA = {
    "type": "object",
    "properties": {
        "say": {"type": "string"},
        "mood": {"type": "string", "enum": list(MOODS)},
        "steps": {"type": "array", "items": {
            "type": "object",
            "properties": {
                "action": {"type": "string", "enum": list(ACTIONS)},
                "target": {"type": "string"},
                "degrees": {"type": "integer"},
            },
            "required": ["action", "target", "degrees"],
            "additionalProperties": False,
        }},
    },
    "required": ["say", "mood", "steps"],
    "additionalProperties": False,
}



JSON_ONLY = ('\n\nAnswer with only one JSON object and nothing else, in exactly this shape: {"say": "...", '
             '"mood": "happy|curious|sleepy|sad|neutral", "steps": [{"action": "...", "target": "", "degrees": 0}]}')


def _earlier():
    """The last few exchanges from before this run, as text for the system prompt."""
    try:
        with open(MEMORY) as f:
            rows = [json.loads(line) for line in f][-20:]
    except (OSError, ValueError):
        return ""
    out = []
    for m in rows:
        if m["role"] == "user":
            heard = m["content"].split("\n")[0].replace("Heard: ", "")
            out.append("They said: " + heard)
        else:
            try:
                out.append("You said: " + json.loads(m["content"])["say"])
            except (ValueError, KeyError):
                pass
    return "\n\nFrom your earlier time awake with this person (most recent last):\n" + "\n".join(out) if out else ""


class LocalMind:
    """An open model served by Ollama, on this machine or on another one over Tailscale (PIXEL_OLLAMA). The default is Dolphin 3,
    a fine-tune made to follow its instructions and character without the usual refusals.
    Needs: `brew services start ollama` and `ollama pull dolphin3:8b`."""
    URL = os.environ.get("PIXEL_OLLAMA", "http://127.0.0.1:11434")

    def __init__(self, model_id):
        self.ok, self.why, self.history, self.model_id = False, "", [], model_id
        try:
            names = [m["name"] for m in self._call("/api/tags", None, 5)["models"]]
        except (OSError, ValueError, KeyError):
            self.why = "Ollama is not running: brew services start ollama"
            return
        if model_id not in names and model_id + ":latest" not in names:
            self.why = "Ollama does not have %s yet: ollama pull %s" % (model_id, model_id)
            return
        self.system = system_prompt() + JSON_ONLY + _earlier()
        self.ok = True

    def _call(self, path, body, timeout):
        req = urllib.request.Request(self.URL + path, None if body is None else json.dumps(body).encode(),
                                     {"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.load(r)

    def reply(self, heard, sees="", doing=""):
        if not self.ok:
            return None
        said = 'Heard: "%s"\nCamera (local model\'s words): %s\nYou were: %s%s' % (
            heard.replace('"', "'"), sees or "nothing described yet", doing or "idle", WHERE())
        user = {"role": "user", "content": said}
        while self.history and self.history[0]["role"] != "user":
            self.history.pop(0)
        t = time.time()
        try:
            r = self._call("/api/chat", {
                "model": self.model_id, "stream": False, "keep_alive": "30m", "format": SCHEMA,
                "options": {"temperature": 0.8, "num_ctx": 8192, "num_predict": 220},
                "messages": [{"role": "system", "content": self.system}] + self.history + [user]}, 60)
            text = r["message"]["content"]
        except (OSError, ValueError, KeyError) as e:
            self.why = "Ollama did not answer: %s" % str(e)[:100]
            return None
        res = shape(text, t)
        if res is None:
            self.why = "the local model's answer was not in the agreed form: %s" % text[:80].replace("\n", " ")
            return None
        self.why = ""
        self.history = (self.history + [user, {"role": "assistant", "content": text}])[-KEEP:]
        keep(said, res["say"])
        return res


def pick(model_id="dolphin3:8b"):
    """(mind, its name), or (None, why) when the model could not be reached."""
    mind = LocalMind(model_id)
    return (mind, model_id) if mind.ok else (None, mind.why)


if __name__ == "__main__":
    import tempfile
    MEMORY = os.path.join(tempfile.mkdtemp(), "talk.jsonl")     # a try-out must not end up in the real memory
    model = os.environ.get("PIXEL_MIND_MODEL", "dolphin3:8b")
    mind, name = pick(model)
    if mind is None:
        sys.exit("no mind available: " + name)
    print("mind:", name)
    for line in sys.argv[1:] or ["Hello Pixel, how are you?"]:
        r = mind.reply(line, sees="person sitting on bed, open floor", doing="exploring")
        if r is None:
            sys.exit("no answer: " + mind.why)
        print("%4d ms  %-44s -> [%s] %s   steps: %s" % (r["ms"], line, r["mood"], r["say"],
              ", ".join("%s%s%s" % (s["action"], " " + s["target"] if s["target"] else "",
                                    " %d" % s["degrees"] if s["degrees"] else "") for s in r["steps"]) or "none"))
