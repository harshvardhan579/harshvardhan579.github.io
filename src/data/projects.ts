export const projectsData = [
  {
    slug: 'apiloom',
    title: 'APILoom',
    year: 2026,
    category: 'AI Infrastructure · Agents · APIs',
    technologies: [
      'FastAPI',
      'Next.js 16',
      'PostgreSQL 16',
      'Docker',
      'Pydantic v2',
      'OpenAI API',
      'HTTPX',
      'Alembic',
    ],
    github: 'https://github.com/harshvardhan579/apiloom',
    live: '',
    summary:
      'Ask for something in plain English and it plans the API calls for you. Anything that would change real data stops and waits for your yes, and each yes works once.',
    shortTools: 'FastAPI, Next.js, PostgreSQL, Docker',
    problem:
      "I can ask a model for a plan. I don't want it to change a live account before I've read the plan. And if a request times out, it might already have worked.",
    interview:
      "I'd approve a write, change one input and run it again. The old approval no longer works. Then I'd cut the connection during a write and show why I record UNKNOWN_OUTCOME.",
    steps: [
      'I use OpenAI function calling to turn a request into steps. Pydantic v2 checks the plan. Each step can only refer to earlier steps.',
      'I tie each approval to the plan version, the inputs and the saved connections. HTTPX runs the steps in order. I only retry a write with an explicit key.',
      'I check the address twice, including when the socket connects. A host can switch to 127.0.0.1 or 169.254.169.254 between those checks. I use Fernet for credentials and hide sensitive headers.',
    ],
    decisions: [
      'I keep the plan in PostgreSQL 16. When I restart, FastAPI looks for unfinished runs. The audit log records which writes have an uncertain outcome.',
      'I chose a fixed plan for replay. I give up branching in v0.1, and I can see exactly which steps will run.',
    ],
    results: [
      'My 1,072 automated tests cover individual functions, the way they work together and security checks. The coverage floor is 80%.',
      'The write deadline test passed 50 times in a row.',
      'Replay adds 0 ms of model time. It makes no model calls.',
    ],
    next: "I'd run independent steps together, import OpenAPI 3.1 plans and add webhooks.",
    code: [
      {
        language: 'python',
        filename: 'apiloom/security/destination_policy.py',
        caption: 'How I check the destination',
        code: 'import ipaddress\nimport socket\n\nBLOCKED_NETWORKS = [\n    ipaddress.ip_network("127.0.0.0/8"),\n    ipaddress.ip_network("10.0.0.0/8"),\n    ipaddress.ip_network("172.16.0.0/12"),\n    ipaddress.ip_network("192.168.0.0/16"),\n    ipaddress.ip_network("169.254.0.0/16"),  # Cloud metadata\n]\n\ndef assert_public_destination(ip_str: str) -> None:\n    ip = ipaddress.ip_address(ip_str)\n    for blocked in BLOCKED_NETWORKS:\n        if ip in blocked:\n            raise SecurityPolicyViolation(f"Target IP {ip_str} is in blocked range: {blocked}")',
      },
      {
        language: 'python',
        filename: 'apiloom/engine/executor.py',
        caption: 'What I record if a write loses its reply',
        code: 'async def execute_mutation_step(step: WorkflowStep, preview_token: str) -> StepResult:\n    verify_token_integrity(preview_token, step)\n    try:\n        response = await client.send(step.request, timeout=step.timeout)\n        return StepResult(status="SUCCESS", http_code=response.status_code)\n    except httpx.NetworkError as exc:\n        if step.is_mutating:\n            # Network boundary crossed; cannot guarantee target did not process mutation\n            return StepResult(status="UNKNOWN_OUTCOME", error=str(exc))\n        raise',
      },
    ],
  },
  {
    slug: 'civicpulse',
    title: 'CivicPulse',
    year: 2026,
    category: 'Applied AI · NLP · Full Stack',
    technologies: [
      'Python',
      'FastAPI',
      'React 19',
      'TypeScript',
      'PostgreSQL 18',
      'LangChain',
      'RoBERTa',
      'Railway',
    ],
    github: 'https://github.com/harshvardhan579/civicpulse',
    live: 'https://frontend-production-d0ad.up.railway.app',
    summary:
      'It helps city teams write to residents. Plain code checks every number the AI writes against the original brief, so made-up ones get caught before a person signs off.',
    shortTools: 'FastAPI, React, LangChain, RoBERTa',
    problem:
      'A draft can sound reasonable and still promise a deadline the city never gave. Asking another model to catch that mistake left the same risk.',
    interview:
      "I'd add a deadline to a draft and run the check. Then I'd put the original draft next to the version a person signed off on. Both are still there.",
    steps: [
      'I use RoBERTa to read survey responses and estimate how residents feel about an issue.',
      'I split the work into 5 steps. Write a draft, critique it, check its numbers in code, revise it and send it to a person.',
      "I look for numbers and time commitments in the text. If the brief doesn't support one, I stop the draft.",
    ],
    decisions: [
      'A model call can take 2 to 5 seconds. I keep database sessions out of that wait so another request can use the connection.',
      'I keep both versions of each edit. That lets me go back and see where people had to correct the model.',
    ],
    results: [
      'I processed and classified 10K+ rows per dataset.',
      "I recorded 100% of human edits alongside the model's proposals.",
    ],
    next: "I'd separate organizations, add roles and group similar issues across responses.",
    code: [
      {
        language: 'python',
        filename: 'civicpulse/guardrails/claim_check.py',
        caption: 'How I check numbers against the brief',
        code: "import re\n\ndef verify_numerical_claims(draft: str, source_brief: str) -> list[str]:\n    # Extract all numerical tokens from draft and source\n    draft_numbers = set(re.findall(r'\\b\\d+(?:\\.\\d+)?%?\\b', draft))\n    brief_numbers = set(re.findall(r'\\b\\d+(?:\\.\\d+)?%?\\b', source_brief))\n    \n    unauthorized = draft_numbers - brief_numbers\n    if unauthorized:\n        return [f\"Draft contains unverified numerical claims: {unauthorized}\"]\n    return []",
      },
    ],
  },
  {
    slug: 'arcade-game',
    title: 'Pocket Arcade',
    year: 2026,
    category: 'Frontend Engineering · Interactive Systems',
    technologies: ['TypeScript', 'Phaser 3', 'React', 'HTML5 Canvas', 'Web Audio API', 'Vite', 'Vercel'],
    github: 'https://github.com/harshvardhan579/arcade-game',
    live: 'https://arcade-game-five.vercel.app/',
    summary:
      'Five small games that run in your browser. Every picture and sound is made by code, so there are no files to wait for.',
    shortTools: 'TypeScript, Phaser, Web Audio',
    problem:
      'I wanted all five games to start without waiting for images or audio. Sound also has to start with a real gesture on mobile Safari.',
    interview:
      "I'd open a game on a phone and tap Start. Then I'd show the oscillator that makes an impact sound and the canvas code that draws the game.",
    steps: [
      'I built Cosmic Runner, Byte Breaker, Neon Orbit, Pixel Siege and Rogue Grid. Phaser 3 runs the games. I draw the shapes on HTML5 Canvas.',
      'I use Web Audio to make jumps, impacts, lasers and the sound at the end of a game. I start the audio context from the Start button.',
    ],
    decisions: [
      "I keep physics separate from the React screens and high scores. A score update shouldn't change how the next frame plays.",
      'I use Vitest and Playwright to check how the games look at different screen sizes.',
    ],
    results: [
      'The 5 games load 0 KB of image and audio assets. I generate 100% of those at runtime.',
      'I aimed for 60 FPS on desktop and mobile. The bundle came in under 200 KB.',
    ],
    next: "I'd try multiplayer rooms over WebSockets and write a generator for the soundtrack.",
    code: [
      {
        language: 'typescript',
        filename: 'arcade/audio/synth.ts',
        caption: 'How I make a sound from a wave',
        code: "export class SoundSynth {\n  private ctx: AudioContext | null = null;\n\n  playLaser() {\n    const ctx = this.getContext();\n    const osc = ctx.createOscillator();\n    const gain = ctx.createGain();\n    \n    osc.type = 'sawtooth';\n    osc.frequency.setValueAtTime(880, ctx.currentTime);\n    osc.frequency.exponentialRampToValueAtTime(110, ctx.currentTime + 0.15);\n    \n    gain.gain.setValueAtTime(0.3, ctx.currentTime);\n    gain.gain.linearRampToValueAtTime(0.01, ctx.currentTime + 0.15);\n    \n    osc.connect(gain);\n    gain.connect(ctx.destination);\n    osc.start();\n    osc.stop(ctx.currentTime + 0.15);\n  }\n}",
      },
    ],
  },
  {
    slug: 'news-verify',
    title: 'NewsVerify',
    year: 2026,
    category: 'Multimodal AI · RAG · Factuality',
    technologies: ['Python', 'LangChain', 'GPT-4o', 'PaddleOCR', 'SerpApi', 'Streamlit'],
    github: 'https://github.com/harshvardhan579/news_verify',
    live: '',
    summary:
      'Give it a claim and it goes looking for real sources. A claim can only stand on what it finds.',
    shortTools: 'LangChain, GPT-4o, PaddleOCR, SerpApi',
    problem:
      'A single sentence can make several claims. A search result might support one and say nothing about the others. Sometimes two sources disagree.',
    interview:
      "I'd split a claim in two and follow each citation back to the search results. Then I'd show what happens when two sources give different answers.",
    steps: [
      'I read images with GPT-4o and PaddleOCR. I break the text into smaller claims and write a search for each one.',
      'I use SerpApi to search Google. I compare the snippets to each part of the claim and show a score with the evidence.',
    ],
    decisions: [
      'I give each search result an index. The model can select an index and my code looks up the link. I flag disagreements for a person to review.',
    ],
    results: [
      'Citations can only use links the search returned. A link can still be a poor match for the claim.',
    ],
    next: "I'd try reverse image search and test whether a smaller model can check a claim in under 100 ms.",
    code: [],
  },
  {
    slug: 'form-eval-app',
    title: 'AI Form Evaluator',
    year: 2026,
    category: 'Edge Computer Vision · Real-Time Systems',
    technologies: ['Python', 'OpenCV', 'MediaPipe', 'FastAPI', 'WebSockets', 'React', 'Vercel'],
    github: 'https://github.com/harshvardhan579/form_eval_app',
    live: 'https://form-eval-app.vercel.app',
    summary:
      'It watches your form through your webcam and coaches you as you move. The video never leaves your browser.',
    shortTools: 'MediaPipe, FastAPI, WebSockets, React',
    problem:
      'The same squat looks different when the camera moves. I also wanted feedback while you were still moving, without sending video to a server.',
    interview:
      "I'd do a shallow squat, then a full one. I'd show when the counter changes and open the WebSocket messages so you can see exactly what leaves the browser.",
    steps: [
      'I use MediaPipe in the browser to follow 33 points on the body at 30 FPS. I use those points to calculate knee, hip and elbow angles.',
      'I send coordinates over a WebSocket to FastAPI. I track the stages of each movement to count reps and send feedback to the browser.',
    ],
    decisions: [
      'I use the line from shoulder to hip as a reference for the 2D coordinates. That helps when someone puts the camera at an angle.',
      'Uploading raw video can add 300 ms or more. I keep 100% of the raw video processing in the browser.',
    ],
    results: [
      'Feedback took less than 50 ms from the webcam to the screen.',
      "The coordinates use about 1 KB/s. A 1080p video stream at 3 MB/s would use about 3,000 KB/s. That's a 99.97% reduction.",
    ],
    next: "I'd try tracking more than one person and drawing a 3D view of the movement.",
    code: [],
  },
  {
    slug: 'hybrid-ml-scheduler',
    title: 'Hybrid ML Scheduler',
    year: 2025,
    category: 'Reinforcement Learning · Distributed Systems',
    technologies: ['Python', 'PyTorch', 'FastAPI', 'Redis', 'WebSockets', 'NumPy', 'Docker'],
    github: 'https://github.com/harshvardhan579/hybrid-ml-scheduler',
    live: '',
    summary:
      "Some jobs belong on a GPU and some don't, and a bad guess keeps everything waiting. I raced six ways of deciding, including one that learned by trial and error.",
    shortTools: 'PyTorch, FastAPI, Redis, WebSockets',
    problem:
      'A short job can finish faster on a CPU if the GPU is busy. With a burst of new jobs, an older one can wait far too long.',
    interview:
      "I'd run the same jobs through two schedulers. For a small batch I can try every placement, so we can see exactly how much time each choice costs.",
    steps: [
      'I simulate machines with different CPUs, GPUs, memory and bandwidth. I compare FIFO, Shortest Job First, a priority queue, Random Forest, Dueling DQN and a brute-force search.',
      'I send the results over WebSockets. I track wait time, how busy the machines are and how close each schedule gets to the best one.',
    ],
    decisions: [
      'I trained the Dueling DQN to estimate how good the current queue is and how much each placement would help.',
      'I made the cost of waiting grow exponentially. That gave the model a reason to pick up older jobs when new ones kept arriving.',
    ],
    results: [
      'I tested 6 ways of assigning jobs. Under heavy load, the DQN finished 28% more jobs per unit of time than FIFO.',
    ],
    next: "I'd try training several schedulers together and connecting the experiment to Kubernetes.",
    code: [],
  },
]
export type Project = (typeof projectsData)[number]
export const getProjectBySlug = (slug: string) => projectsData.find((p) => p.slug === slug)
