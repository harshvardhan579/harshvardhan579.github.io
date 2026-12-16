# Harshvardhan Singh

[harshvardhan579.github.io](https://harshvardhan579.github.io) is a static Next.js site about my work in AI and software engineering.

## Run locally

Use Node.js 22 or newer. Install with `npm ci` and run `npm run dev` for editing.

To preview the same static files that GitHub Pages serves, run the following command and open [127.0.0.1:3000](http://127.0.0.1:3000).

```sh
npm run build && npm start
```

The export lives in `out/`. The local server only listens on the loopback interface. Set `PORT` to use another port.

## How it works

- One set of components renders the home page, the [project list](https://harshvardhan579.github.io/projects/) and each project. The static HTML contains the copy and links. With JavaScript disabled, the details stay expanded.
- A pointer, keyboard focus or native touch scrolling moves the emphasis through the list. The resting buttons provide the measurements. Only their contents move.
- Select a project to open its own URL. Use Back, select the heading, or drag the heading down to return to the list. A direct visit has a regular link back to Work.
- Tap the next title or start a fresh upward drag at the end of the page. Wheel events and momentum cannot advance to another project.
- Sound starts off. Turning it on enables Web Audio and a light tap where vibration is supported. The site follows system color and motion preferences.

## Editing

The project, experience, education, skill and contact data live in `src/data/`. The introduction, biography and invitation are in `src/data/profile.ts`. The six diagrams use the stage lists in `src/components/Diagram.tsx`.

The interaction code lives in `src/lib/`. Bricolage Grotesque and its license are in `src/app/fonts/`. Run `node scripts/preview.mjs` to regenerate the social preview with the local font.

## Checks

```sh
npm run lint
npm run typecheck
npm test
npm run build
npm run content
npx playwright install chromium webkit
npm run e2e
```

The content check compares page text and link destinations with the pre-redesign snapshot. A fresh checkout needs the history containing commit `f346c49` to reconstruct it. Scripts and templates are excluded.

Playwright starts the static server automatically. To use a running server instead, set `PLAYWRIGHT_TEST_BASE_URL`. The tests cover both engines at 1440×900, 390×844 and 320×568. The small viewports enable touch.

With the static server running, use `npm run benchmark` for Chromium frame intervals, LCP and CLS under 4× CPU throttling. Run `npm run benchmark -- --trace` separately to time main-thread frame tasks. Both use a local connection. The idle sample gives a reference for the browser's refresh timing.

## Publishing

A push to `main` publishes the export through the existing GitHub Pages workflow. Keep design experiments on a separate branch.
