// Each inner list is a stage. Adjacent items in a stage run side by side.
type Stage = string[][]
const flows: Record<string, [string, ...Stage[]]> = {
  apiloom: [
    'PLANNING VS EXECUTION BOUNDARY',
    [
      ['PROBABILISTIC', 'OPENAI PLANNER', 'Structured Function Call'],
      ['VALIDATION', 'PYDANTIC RUNBOOK', 'Acyclic Plan Schema'],
    ],
    [['ONE-USE MUTATION APPROVAL TOKEN']],
    [
      ['DETERMINISTIC', 'GUARDED HTTPX', 'SSRF & Mutation Policy'],
      ['IMMUTABLE', 'POSTGRESQL AUDIT', 'UNKNOWN_OUTCOME Semantics'],
    ],
  ],
  civicpulse: [
    'BOUNDED WORKFLOW TOPOLOGY',
    [['GENERATE'], ['AI CRITIQUE']],
    [['DETERMINISTIC GATE', 'CLAIM CHECK (NO LLM)', 'Rejects ungrounded numerical claims']],
    [['REVISION'], ['HUMAN REVIEW']],
  ],
  'arcade-game': [
    'ZERO-ASSET CANVAS ENGINE',
    [
      ['0 KB', 'Assets'],
      ['60 FPS', 'Fixed Step'],
      ['5 Games', 'Canvas'],
    ],
    [
      [
        'WEB AUDIO SYNTHESIZER',
        'REAL-TIME ADSR',
        'Oscillator → Exponential Frequency Decay → Dynamic Waveforms',
      ],
    ],
  ],
  'news-verify': [
    'MULTIMODAL SYNTHESIS',
    [
      ['VISION & OCR', 'EXTRACT CLAIM'],
      ['DECOMPOSITION', 'SUB-ASSERTIONS'],
    ],
    [['EVIDENCE GROUNDING ENGINE', 'SerpApi Retrieval → Strict Index-Constrained Citations']],
  ],
  'form-eval-app': [
    'EDGE POSE KINEMATICS',
    [
      ['IN-BROWSER WASM', '33 LANDMARKS'],
      ['TRANSPORT', 'WEBSOCKETS'],
    ],
    [['PRIVACY GUARANTEE', 'Raw video never leaves client device']],
  ],
  'hybrid-ml-scheduler': [
    'RL VS ORACLE BENCHMARK',
    [
      ['LEARNED POLICY', 'DUELING DQN'],
      ['GROUND TRUTH', 'ORACLE OPTIMUM'],
    ],
    [['6 Scheduling Policies Raced Live Across Cluster Workloads']],
  ],
}

export function Diagram({ slug }: { slug: string }) {
  const [caption, ...stages] = flows[slug]
  return (
    <figure>
      <figcaption>{caption}</figcaption>
      {stages.map((stage, i) => (
        <div key={i} className="stage">
          {stage.map(([name, value, note]) => (
            <div key={name}>
              <span>{name}</span>
              {value && <strong>{value}</strong>}
              {note && <span>{note}</span>}
            </div>
          ))}
        </div>
      ))}
    </figure>
  )
}
