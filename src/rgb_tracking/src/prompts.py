"""Use one shared YOLOE vocabulary for the scene, keeping neighbouring detections."""

from contextlib import chdir
import re


def phrase(label):
    """Convert model keys such as RedApple or red_apple into text prompts."""
    text = re.sub(r"(?<=[a-z0-9])(?=[A-Z])", " ", label.replace("_", " "))
    return " ".join(text.lower().split())


def select_classes(model, weights, labels, vocabulary):
    from ultralytics import YOLOE

    if isinstance(model, YOLOE) and labels:
        prompts = list(dict.fromkeys(phrase(label) for label in (*vocabulary, *labels)))
        if not all(prompts):
            raise ValueError("Use a descriptive object name or set tracking.detector_classes.")
        # Ultralytics looks up the MobileCLIP text encoder in the working directory.
        # set_classes reuses embeddings when the ordered prompts are unchanged.
        with chdir(weights.parent):
            model.set_classes(prompts)
        labels = {phrase(label) for label in labels}
    ids = [i for i, name in model.names.items() if name in labels]
    if labels and not ids:
        raise ValueError(f"No matching class in {weights.name} for {', '.join(labels)}.")
    return ids
