import { contactData as person } from '@/data/contact'
import { principlesData } from '@/data/principles'
import { profile } from '@/data/profile'
import { Work, Footer } from './Lines'
import { Intro } from './Intro'
import { Timeline } from './Timeline'
import { Skills } from './Skills'

export function Home() {
  return (
    <>
      <Intro />
      <Timeline />
      <Work />
      <Skills />
      <section id="about">
        <h2>About</h2>
        <div className="columns">
          {profile.bio.map((p) => (
            <p key={p}>{p}</p>
          ))}
          {profile.focus.map((f) => (
            <div key={f.title}>
              <h3>{f.title}</h3>
              <p className="quiet">{f.description}</p>
            </div>
          ))}
        </div>
        <h2>Principles</h2>
        <div className="columns">
          {principlesData.map((p) => (
            <div key={p.title}>
              <h3>{p.title}</h3>
              <p>{p.statement}</p>
              <p className="quiet">{p.elaboration}</p>
            </div>
          ))}
        </div>
      </section>
      <section id="contact">
        <h2>{profile.heading}</h2>
        <p className="quiet">{profile.invitation}</p>
        <address className="links">
          <a href={person.emailHref}>{person.email}</a>
          <a href={person.phoneHref}>{person.phone}</a>
          <a href={person.github}>{person.githubDisplay}</a>
          <a href={person.linkedin}>{person.linkedinDisplay}</a>
        </address>
      </section>
      <Footer />
    </>
  )
}
