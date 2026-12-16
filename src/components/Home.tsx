import { contactData as person } from '@/data/contact'
import { experienceData } from '@/data/experience'
import { educationData } from '@/data/education'
import { skillsData } from '@/data/skills'
import { principlesData } from '@/data/principles'
import { profile } from '@/data/profile'
import { Earlier, Line, Paragraphs, Sound, Words, Work } from './Lines'

export function Name() {
  return (
    <h1 className="name" aria-label={person.name}>
      {Array.from(person.name, (letter, i) => (
        <span aria-hidden="true" key={i}>
          {letter}
        </span>
      ))}
    </h1>
  )
}

export function Home() {
  return (
    <>
      <header>
        <Name />
        <p className="intro">{profile.intro}</p>
        <nav className="links personal">
          <a href={person.resumeUrl}>Résumé</a>
          <a href={person.emailHref} aria-label={'Email ' + person.email}>
            {person.email}
          </a>
          <a href={person.github}>GitHub</a>
          <a href={person.linkedin}>LinkedIn</a>
          <Sound />
        </nav>
      </header>
      <Work />
      <section id="experience">
        <h2 className="group">Experience</h2>
        {experienceData.map((job, i) => (
          <Line
            key={job.company}
            id={i ? 'penn-state' : 'big-vision'}
            title={job.company}
            hint={job.role}
            year={job.period.slice(-4)}
          >
            <p className="quiet">
              {job.type} · {job.location} · {job.period}
            </p>
            <p>{job.summary}</p>
            <Paragraphs items={job.bullets} />
            {job.verifiedMetrics?.map((m) => (
              <p key={m.label}>
                <strong>{m.value}</strong> {m.label}
              </p>
            ))}
            <Words items={job.technologies} />
          </Line>
        ))}
      </section>
      <section id="education">
        <h2 className="group">Education</h2>
        {educationData.map((degree, i) => (
          <Line
            id={i ? 'bachelors' : 'masters'}
            key={degree.degree}
            title={degree.degree}
            hint={degree.institution}
            year={degree.period.slice(-4)}
          >
            <p>
              {degree.major} · {degree.location} · {degree.period}
            </p>
            <p>{degree.focus}</p>
            {degree.coursework && <Words items={degree.coursework} />}
          </Line>
        ))}
      </section>
      <section id="skills">
        <h2 className="group">Skills</h2>
        {skillsData.map((s) => (
          <Line key={s.id} id={s.id} title={s.title} hint={s.skills.slice(0, 2).join(' · ')}>
            <p>{s.description}</p>
            <Words items={s.skills.slice(2)} />
          </Line>
        ))}
      </section>
      <section>
        <Line id="about" title="About" hint={person.role}>
          {profile.bio.map((p) => (
            <p key={p}>{p}</p>
          ))}
          {profile.focus.map((f) => (
            <div key={f.title}>
              <h3>{f.title}</h3>
              <p>{f.description}</p>
            </div>
          ))}
          {principlesData.map((p) => (
            <div key={p.title}>
              <h3>{p.title}</h3>
              <p>{p.statement}</p>
              <p className="quiet">{p.elaboration}</p>
            </div>
          ))}
        </Line>
      </section>
      <Earlier />
      <section>
        <Line id="contact" title="Contact" hint={person.location}>
          <h3>{profile.heading}</h3>
          <p>{profile.invitation}</p>
          <address>
            <a href={person.emailHref}>Email</a>
            <a href={person.phoneHref}>{person.phone}</a>
            <a href={person.github}>{person.githubDisplay}</a>
            <a href={person.linkedin}>{person.linkedinDisplay}</a>
          </address>
        </Line>
      </section>
    </>
  )
}
