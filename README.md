# Harshvardhan Singh

[harshvardhan579.github.io](https://harshvardhan579.github.io) is my portfolio of AI and software engineering work. The home page connects my introduction to 144 attention maps, shows where I studied and worked on one timeline and gives each of my six projects a small working example.

## Run locally

Use Node.js 22.12 or newer. Run `npm ci` on a fresh checkout. Use `npm run dev` while editing.

To inspect the static export, run the following command and open [127.0.0.1:3000](http://127.0.0.1:3000).

```sh
npm run build && npm start
```

Next.js writes the site to `out/`. The preview server binds to the loopback interface. Set `PORT` to change its port. The footer reads the current Git commit and UTC date at build time. Rebuild after committing to update it. The commit link becomes public once that commit is on GitHub.

## Reproduce the attention maps

The input is the exact introduction in `src/data/profile.ts`. The model is [FacebookAI/roberta-base](https://huggingface.co/FacebookAI/roberta-base/tree/e2da8e2f811d1448a5b465c236feacd80ffbac7b). The checkpoint, Python version and package versions are pinned in [scripts/attention.py](scripts/attention.py). The regular site build uses the committed output and needs no model download.

```sh
uv run scripts/attention.py
```

To use a local copy of the same checkpoint, append `--local /path/to/checkpoint`. The script runs on CPU in evaluation mode. It keeps the 12 layers and 12 heads separate. For each word pair it averages over the source word's token pieces and adds the probability assigned to the destination word's pieces. Special tokens and trailing punctuation stay in the model input. They are omitted from the displayed grid, so a displayed row can sum to less than one.

- `public/attention.f32` contains little-endian float32 values in layer, head, source word, destination word order. There is no smoothing or normalization of the stored attention.
- `src/lib/attention.json` holds the provenance, checksum and initial row for the exported HTML. The starting head is the one with the greatest weight from “them” to “products”. The caption reports the largest weight to another displayed word. Attention is a model measurement, not proof of a linguistic relationship.
- Colour uses a square-root scale to reveal small weights. The sentence emphasizes the strongest destination and suppresses weak secondary highlights. The map lens only changes tile sizes.
- With the exported preview running, run `node scripts/preview.mjs` to update the social preview, map favicon and light and dark stills for browsers without JavaScript.

## Interactions

Point at a word or map, drag horizontally or use the arrow keys. Page Up and Page Down step through the layers. The sound control starts off and enables Web Audio ticks and vibration where available. Vertical scrolling stays native. The page follows the system colour scheme and motion preference.

The timeline uses the year or month precision in `src/data/`. Later end dates are farther along the colour scale. Overlapping earlier builds occupy separate tracks. The skill view counts each matching role or project once using its listed technologies and explicit evidence of implemented features. The matching rules live in `src/components/Skills.tsx`.

The examples are local simulations. No model or camera runs on a visitor's device. The project header keeps the example state and adds a live readout. The brick breaker is a standalone example. The scheduler compares two placement rules against all 256 assignments of eight jobs to two devices. The logic lives in `src/lib/examples.ts`.

The project title and case study links lead to the same static URL. Back, the heading and a downward drag return to the previous view. At the bottom, tap the next title or begin a fresh upward pull. Wheel momentum cannot trigger a page change. Without JavaScript the content stays expanded and ordinary links work.

## Verification

```sh
npm run lint
npm run typecheck
npm test
npm run build
npm run content
npx playwright install chromium webkit
npm run e2e
```

The content audit checks script-free HTML and link destinations against the original text. Reconstructing the baseline in a new checkout requires the history containing commit `f346c49`. The browser tests start the static server automatically and cover Chromium and WebKit at 1440×900, 390×844 and 320×568 with touch on both phone sizes. Set `PLAYWRIGHT_TEST_BASE_URL` to reuse a running server.

With the preview running, use `npm run benchmark` for local LCP, CLS and animation frame intervals during a map drag under 4× CPU throttling in Chromium. Use `npm run benchmark -- --trace` separately to measure the main thread's rendering tasks. The idle measurement captures the browser's own frame cadence.

A push to `main` publishes the site through GitHub Pages.
