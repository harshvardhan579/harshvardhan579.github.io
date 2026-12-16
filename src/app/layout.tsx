import type { Metadata, Viewport } from 'next'
import localFont from 'next/font/local'
import { contactData as person } from '@/data/contact'
import { profile } from '@/data/profile'
import './globals.css'

const recursive = localFont({
  src: './fonts/Recursive.woff2',
  weight: '300 800',
  display: 'swap',
})

export const metadata: Metadata = {
  metadataBase: new URL('https://harshvardhan579.github.io'),
  title: person.name + ' — ' + person.role,
  description: profile.intro,
  authors: [{ name: person.name }],
  twitter: { card: 'summary_large_image' },
}

export const viewport: Viewport = { viewportFit: 'cover', colorScheme: 'light dark' }

export default function Layout({ children }: { children: React.ReactNode }) {
  const personData = {
    '@context': 'https://schema.org',
    '@type': 'Person',
    name: person.name,
    jobTitle: person.role,
    sameAs: [person.github, person.linkedin],
  }
  return (
    <html lang="en" className={recursive.className}>
      <body>
        <script
          type="application/ld+json"
          dangerouslySetInnerHTML={{ __html: JSON.stringify(personData) }}
        />
        <noscript>
          <style>
            {
              '.panel{height:auto!important}.enhanced{display:none!important}.maps{background:center/contain no-repeat url(/attention-light.png);aspect-ratio:1} @media(prefers-color-scheme:dark){.maps{background-image:url(/attention-dark.png)}}'
            }
          </style>
        </noscript>
        {children}
      </body>
    </html>
  )
}
