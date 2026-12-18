import type { Metadata, Viewport } from 'next'
import localFont from 'next/font/local'
import { contactData as person } from '@/data/contact'
import { profile } from '@/data/profile'
import './globals.css'

const mona = localFont({
  src: './fonts/MonaSans.woff2',
  weight: '200 900',
  display: 'swap',
})

export const metadata: Metadata = {
  metadataBase: new URL('https://harshvardhan579.github.io'),
  title: person.name + ' | ' + person.role,
  description: profile.intro,
  authors: [{ name: person.name }],
  twitter: { card: 'summary_large_image' },
}

export const viewport: Viewport = { viewportFit: 'cover', colorScheme: 'dark' }

export default function Layout({ children }: { children: React.ReactNode }) {
  const personData = {
    '@context': 'https://schema.org',
    '@type': 'Person',
    name: person.name,
    jobTitle: person.role,
    sameAs: [person.github, person.linkedin],
  }
  return (
    <html lang="en" className={mona.className}>
      <body>
        <script
          type="application/ld+json"
          dangerouslySetInnerHTML={{ __html: JSON.stringify(personData) }}
        />
        <noscript>
          <style>
            {
              '.requires-js,canvas,.visual-labels{display:none!important}.scene .frame{height:auto!important;min-height:0!important;padding-block:54px!important}.scene{height:auto!important;min-height:0!important}.scene .copy{margin:0!important}.topbar{position:relative!important}'
            }
          </style>
        </noscript>
        {children}
      </body>
    </html>
  )
}
