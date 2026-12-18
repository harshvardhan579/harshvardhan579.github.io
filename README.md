# Harshvardhan Singh

[My site](https://harshvardhan579.github.io) takes one night to scroll through. A building has 144 windows. They become my timeline, 144 attention heads, six things I built, a skyline, the things I do after work and the sun.

## Run it

Use Node.js 22.12 or newer. On a fresh checkout run `npm ci`. Use `npm run dev` while editing, or serve the static site on [127.0.0.1:3000](http://127.0.0.1:3000).

```sh
npm run build && npm start
```

Next.js writes the export to `out/`. The preview server binds to loopback. Set `PORT` to change the port. Mona Sans and its license live in `src/app/fonts/`. The build works without fetching any fonts or model weights.

## How the night works

- `src/components/Story.tsx` renders the whole story as HTML. `Pages.tsx` contains the project headers, interviews, details and work list. Ordinary links and native details also work without JavaScript.
- `src/lib/windows.ts` assigns each window a destination, size, angle and colour. Scroll position sets the two scenes and their blend. A spring keeps the current velocity when its destination changes. Reduced motion uses the nearest layout immediately. The browser owns scrolling.
- `src/lib/night.ts` handles input and the drawing loop. `Site.tsx` keeps the same canvas, windows and play state when a visitor opens a project from home and goes back. All six detail pages have their own static URLs.
- Tab reaches each interaction. Use arrows on the building, words, heads, checker, paddle, hips and skills. Space operates the selected light or moves the hips. A full squat counts after the knee passes below 95° and returns above 155°. On a phone, hold the stage or the Space key to squat and release to stand.
- The six project scenes are examples. The schedule compares first come, first served with all 256 assignments of eight jobs. The checker compares two arrays. No model or camera runs on the visitor’s device.
- The only saved play state is a string of 144 lights in local storage. The closing line counts actions during this visit. Sound starts off. Web Audio builds each note from a shared pentatonic scale.
- The work list at `/projects/` includes the 12 earlier builds. Links with `#work`, `#academic`, `#contact`, `?section=` and `?tab=` still resolve.

## Try the phone layout

On a trusted home Wi-Fi network, run `npm run dev -- --hostname "$(ipconfig getifaddr en0)" --port 3000` on a Mac whose Wi-Fi interface is en0. Open the Network address printed by Next.js in Safari on a phone connected to the same network. Stop the server with Control-C.

In portrait below 820 px the canvas occupies the top band and the rest is ordinary scrolling HTML. The band keeps its size through toolbar changes up to 140 px. A vertical swipe can start anywhere in the band. The calendar splits months between simultaneous roles. Tap a month again to cycle the roles. Tapping the building lights a cross. Tap to run CivicPulse, add a ball in Pocket Arcade or knock out a support in NewsVerify. Phones with vibration support give a light tap.

The month coordinates, measurements and multi-ball physics are in `src/lib/phone.ts`. Use `npm run benchmark -- --phone` for 390 × 664 and 375 × 548.

## Reproduce the attention data

The sentence comes from `src/data/profile.ts`. The checkpoint is [FacebookAI/roberta-base](https://huggingface.co/FacebookAI/roberta-base/tree/e2da8e2f811d1448a5b465c236feacd80ffbac7b). Python and package versions are pinned in [scripts/attention.py](scripts/attention.py).

```sh
uv run scripts/attention.py
```

Append `--local /path/to/checkpoint` to use a local copy. The script runs on CPU in evaluation mode. It averages over source word pieces and sums attention on destination word pieces. Punctuation and special tokens remain in the model input. The displayed words omit them, so displayed rows can sum to less than one.

`public/attention.f32` contains little-endian floats in layer, head, source word, destination word order. `src/lib/attention.json` records the checkpoint, checksum and initial row. Layer 5, head 10 gives the strongest weight from “it” to “AI”. For each window I take the strongest weight beyond the word and its immediate neighbours. A square-root scale makes small weights visible. The stored values have no smoothing or rescaling. An attention weight alone cannot tell us why a model made a decision.

## Check it

```sh
npm run lint
npm run typecheck
npm test
npm run build
npm run content
npx playwright install chromium webkit
npm run e2e
```

The browser tests start a preview server. To use an existing server set `PLAYWRIGHT_TEST_BASE_URL`. The content check reads all eight exported documents with scripts removed. The fact tests compare names, dates, institutions, technologies and links with `src/test/facts.json`.

With the preview running, `npm run benchmark` compares idle and scrolling frame intervals at 4× CPU throttling. `npm run benchmark -- --trace` separately measures main-thread rendering tasks. Both runs report local LCP and CLS. Run `node scripts/preview.mjs` to update the social image and favicon from the opening frame.
