import fs from 'node:fs'
import * as cbor from 'cbor2'

const INPUT_DIR = 'profiles'
const OUTPUT_DIR = 'profiles_converted'

if (fs.existsSync(OUTPUT_DIR)) fs.rmSync(OUTPUT_DIR, { recursive: true, force: true })
fs.mkdirSync(OUTPUT_DIR)

const profiles = fs.readdirSync(INPUT_DIR, { recursive: true })

for (const profile of profiles) {
    if (!profile.includes(".")) {
        fs.mkdirSync(`${OUTPUT_DIR}/${profile}`)
        continue
    }

    if (!profile.endsWith(".json")) {
        console.log('Ignoring', profile)
        continue
    }

    console.log('Processing', profile)

    const content = JSON.parse(fs.readFileSync(`${INPUT_DIR}/${profile}`))

    fs.writeFileSync(`${OUTPUT_DIR}/${profile.replace(/json$/, 'cbor')}`, cbor.encode(content))
}
