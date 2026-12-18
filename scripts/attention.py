# /// script
# requires-python = ">=3.12,<3.13"
# dependencies = ["torch==2.9.1", "transformers==4.57.3", "numpy==2.3.5"]
# ///
"""Run with uv run scripts/attention.py. No inference is done in the browser."""

import argparse
import hashlib
import json
from pathlib import Path
import re

import numpy as np
import torch
from transformers import RobertaModel, RobertaTokenizerFast

ROOT = Path(__file__).resolve().parents[1]
MODEL = 'FacebookAI/roberta-base'
REVISION = 'e2da8e2f811d1448a5b465c236feacd80ffbac7b'


@torch.inference_mode()
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--local', type=Path, help='Local copy of the pinned checkpoint')
    local = parser.parse_args().local
    # Protect the caption from accidentally using weights from another checkpoint.
    if local:
        assert hashlib.file_digest((local / 'model.safetensors').open('rb'), 'sha256').hexdigest() == '5bde1d28afb363d0103324efeb5afc8b2b397fe5e04beabb9b1ef355255ade81'
    torch.set_num_threads(1)
    tokenizer = RobertaTokenizerFast.from_pretrained(local or MODEL, revision=REVISION)
    model = RobertaModel.from_pretrained(local or MODEL, revision=REVISION,
                                        attn_implementation='eager', add_pooling_layer=False).eval()
    profile = (ROOT / 'src/data/profile.ts').read_text()
    sentence = re.search(r"intro:\s*'([^']+)'", profile)[1]
    encoded = tokenizer(sentence, return_offsets_mapping=True, return_tensors='pt')
    offsets = encoded.pop('offset_mapping')[0].tolist()
    words = list(re.finditer(r'[^\s]+(?<![.,])', sentence))
    groups = [[i for i, (a, b) in enumerate(offsets)
               if a < b and word.start() <= a and b <= word.end()] for word in words]
    assert all(groups)
    attention = torch.cat(model(**encoded, output_attentions=True).attentions).flatten(0, 1)
    # Average over query pieces, sum probability mass on destination pieces.
    # Standalone punctuation and special tokens are omitted, never renormalized.
    rows = torch.stack([attention[:, ids, :].mean(dim=1) for ids in groups], dim=1)
    maps = torch.stack([rows[:, :, ids].sum(dim=2) for ids in groups], dim=2).numpy()
    assert maps.shape == (144, len(words), len(words))
    labels = [word.group() for word in words]
    query = labels.index('it')
    head = int(maps[:, query, labels.index('AI')].argmax())
    data = maps.astype('<f4').tobytes()
    (ROOT / 'public/attention.f32').write_bytes(data)
    metadata = dict(model=MODEL, revision=REVISION, sentence=sentence, query=query, head=head,
                    sha256=hashlib.sha256(data).hexdigest(), row=maps[head, query].tolist())
    (ROOT / 'src/lib/attention.json').write_text(json.dumps(metadata, indent=2) + '\n')
    print(metadata)
    print(head // 12 + 1, head % 12 + 1, labels[int(maps[head, query].argmax())])


if __name__ == '__main__':
    main()
