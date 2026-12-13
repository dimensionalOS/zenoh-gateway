#!/usr/bin/env -S deno run --allow-all
// Two cameras at once, then a third subscription that recycles a closed one's m-line, in one page (a phone showing a
// main view and a mini view). Firefox offers every video m-line after the first at port 0 with a=bundle-only, which
// the gateway once took as rejected: the second camera never bound ("the offer had no new m-line"), and the failed
// renegotiation left the connection refusing every later offer. Against the gateway's examples/degrade_server (CAMS=2).
// Pass: each subscription gets video frames within 10 s.
// Usage: BROWSER=firefox deno run --allow-all --unstable-net client/test/two_cameras.ts   (without BROWSER: Chrome)

import { openPage } from "./browser.ts"

const root = new URL("../..", import.meta.url).pathname
const scratch = await Deno.makeTempDir({ prefix: "zenoh-gateway-two-cameras-" })
await Deno.mkdir(`${scratch}/client`)
await Deno.writeTextFile(`${scratch}/blank.html`, `<!doctype html><html><head><meta charset="utf-8"></head><body></body></html>`)
const bundled = await new Deno.Command(Deno.execPath(), { args: ["bundle", "--quiet", "--platform", "browser", "-o", `${scratch}/client/zenoh_gateway.js`, `${root}client/zenoh_gateway.ts`] }).output()
if (bundled.code !== 0) {
    throw new Error(`deno bundle failed: ${new TextDecoder().decode(bundled.stderr)}`)
}
const build = await new Deno.Command("cargo", { args: ["build", "--release", "--example", "degrade_server"], cwd: `${root}gateway`, stderr: "inherit" }).output()
if (build.code !== 0) {
    throw new Error("cargo build failed")
}
const targetDir = Deno.env.get("CARGO_TARGET_DIR") ?? `${root}gateway/target`
const server = new Deno.Command(`${targetDir}/release/examples/degrade_server`, { args: [scratch], stdout: "piped", stderr: "inherit", env: { CAMS: "2" } }).spawn()
const serverUrl = await (async () => {
    for await (const chunk of server.stdout.pipeThrough(new TextDecoderStream())) {
        const match = chunk.match(/listening on (\S+)/)
        if (match) {
            return match[1]
        }
    }
    throw new Error("degrade_server exited")
})()

let failures: string[] = []
const page = await openPage(`${serverUrl}/blank.html`, 120_000)
try {
    failures = await page.evaluate(async (url: string) => {
        const { connect } = await import("/client/zenoh_gateway.js")
        const client = await connect(url, { heartbeatHz: 5, heartbeatMisses: 50 })
        const failures: string[] = []
        const watch = (key: string) => {
            const seen = { frames: 0, errors: [] as string[] }
            const subscription = client.subscribe(key, { delivery: "latest", encoding: "test-cam" }, (message: any) => {
                if (message.video) {
                    seen.frames++
                }
            })
            subscription.ready().catch((error: Error) => seen.errors.push(error.message))
            return { subscription, seen }
        }
        const framesWithin = async (seen: { frames: number }, name: string) => {
            const started = performance.now()
            while (seen.frames < 3 && performance.now() - started < 10_000) {
                await new Promise((resolve) => setTimeout(resolve, 50))
            }
            if (seen.frames < 3) {
                failures.push(`${name}: only ${seen.frames} video frames in 10 s`)
            }
        }
        const main = watch("robot/cam0")
        await framesWithin(main.seen, "first camera")
        const mini = watch("robot/cam1")
        await framesWithin(mini.seen, "second camera")
        await framesWithin(main.seen, "first camera, beside the second")
        // the mini view switches cameras: its m-line is dropped and the next subscription's offer recycles it
        mini.subscription.close()
        const again = watch("robot/cam1")
        await framesWithin(again.seen, "second camera, reopened")
        for (const { seen } of [main, mini, again]) {
            failures.push(...seen.errors)
        }
        return failures
    }, [serverUrl])
} finally {
    await page.close()
    server.kill("SIGTERM")
    await server.status
}
if (failures.length) {
    console.log(`FAIL\n${failures.join("\n")}`)
    Deno.exit(1)
}
console.log("PASS")
Deno.exit(0)
