#!/usr/bin/env -S deno run --allow-all --unstable-net
// The debug recorder records both sides into one file: with ZENOH_GATEWAY_DEBUG_LOG set, the gateway writes each
// connection's samples (channel rates, round trip, heartbeats), the host's, and its events, and the page (seeing
// `debugLog` in the features) sends its own samples into the same file. A paused heartbeat must be flagged on the
// gateway (heartbeat_missed, deadman_fired) and the page (gateway_tripped). Loopback, examples/degrade_server, real Chrome.
// Usage: deno run --allow-all --unstable-net client/test/debug_log.ts

import { openPage } from "./browser.ts"

const root = new URL("../..", import.meta.url).pathname
const scratch = await Deno.makeTempDir({ prefix: "zenoh-gateway-debug-log-" })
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
const logFile = `${scratch}/debug.jsonl`
const targetDir = Deno.env.get("CARGO_TARGET_DIR") ?? `${root}gateway/target`
const server = new Deno.Command(`${targetDir}/release/examples/degrade_server`, {
    args: [scratch],
    env: { CAMS: "1", CAM_SIZE: "320x240", CLOUD_BYTES: "1200", MAP_BYTES: "0", ZENOH_GATEWAY_DEBUG_LOG: logFile },
    stdout: "piped",
    stderr: "inherit",
}).spawn()
const url = await (async () => {
    for await (const chunk of server.stdout.pipeThrough(new TextDecoderStream())) {
        const match = chunk.match(/listening on (\S+)/)
        if (match) {
            return match[1]
        }
    }
    throw new Error("degrade_server exited")
})()

const page = await openPage(`${url}/blank.html`, 60_000)
const failures: string[] = []
try {
    const pageFlags: string[] = await page.evaluate(async (url: string) => {
        const { connect } = await import("/client/zenoh_gateway.js")
        const client = await connect(url, { heartbeatHz: 5, heartbeatMisses: 3 })
        const cloud = client.subscribe("robot/cloud0", { encoding: "test-cloud" }, () => {})
        const cmdVel = client.publisher("robot/cmd_vel", { priority: 1 })
        await cmdVel.ready()
        await cmdVel.setDeadman(new Uint8Array(4))
        const driving = setInterval(() => cmdVel.put(new Uint8Array(8)), 50)
        await new Promise((resolve) => setTimeout(resolve, 4000))
        // the controls going quiet: the gateway's deadline passes and it fires the deadman
        client.pauseHeartbeat()
        await new Promise((resolve) => setTimeout(resolve, 2000))
        client.resumeHeartbeat()
        await new Promise((resolve) => setTimeout(resolve, 2500))
        clearInterval(driving)
        const flags = client.debugLog?.flags.map((flag: { name: string }) => flag.name) ?? ["no recorder"]
        ;(await cloud).close?.()
        client.close()
        return flags
    }, [url])
    console.log(`page flags: ${pageFlags.join(", ")}`)
    if (!pageFlags.includes("gateway_tripped")) {
        failures.push(`page: want a gateway_tripped flag, got ${pageFlags.join(", ") || "none"}`)
    }
} finally {
    await page.close()
    server.kill()
}
const lines = (await Deno.readTextFile(logFile)).split("\n").filter(Boolean).map((line) => JSON.parse(line))
const count = (test: (line: Record<string, unknown>) => boolean) => lines.filter(test).length
const gatewaySamples = lines.filter((line) => line.src === "gateway" && line.kind === "sample")
const cmdVel = gatewaySamples.flatMap((line) => line.channels).filter((channel) => channel.key === "robot/cmd_vel" && channel.rates.receivedPerSec !== null)
const cloud = gatewaySamples.flatMap((line) => line.channels).filter((channel) => channel.key === "robot/cloud0" && channel.rates.receivedPerSec !== null)
console.log(`${lines.length} lines: ${gatewaySamples.length} gateway samples, ${count((line) => line.kind === "host")} host, ${count((line) => line.src === "page")} page`)
console.log(`flags: ${lines.filter((line) => line.kind === "flag").map((line) => `${line.src}:${line.name}`).join(", ")}`)
console.log(`cmd_vel from the page, msgs/s: ${cmdVel.map((channel) => Math.round(channel.rates.receivedPerSec)).join(" ")}`)
console.log(`cloud0 from zenoh, msgs/s: ${cloud.map((channel) => Math.round(channel.rates.receivedPerSec)).join(" ")}`)
if (gatewaySamples.length < 5) {
    failures.push(`want a gateway sample a second, got ${gatewaySamples.length}`)
}
if (count((line) => line.kind === "host") < 5) {
    failures.push("want a host sample a second")
}
if (count((line) => line.src === "page" && line.kind === "sample") < 5) {
    failures.push("want the page's samples in the gateway's file")
}
if (!gatewaySamples.some((line) => line.localNetwork === true && typeof line.rttMs === "number")) {
    failures.push("want samples with the page's round trip on a local network")
}
// cmd_vel: the rate the gateway saw matches what the page says it sent (a busy page's timer sends fewer than 20 a second)
const median = (values: number[]) => [...values].sort((a, b) => a - b)[Math.floor(values.length / 2)]
const pageSent = lines.filter((line) => line.src === "page" && line.kind === "sample").flatMap((line) => line.channels)
    .filter((channel) => channel.key === "robot/cmd_vel" && channel.messagesPerSec > 0).map((channel) => channel.messagesPerSec)
const gatewayGot = cmdVel.map((channel) => channel.rates.receivedPerSec).filter((rate) => rate > 0)
console.log(`cmd_vel sent by the page, msgs/s: ${pageSent.map(Math.round).join(" ")}`)
if (pageSent.length === 0 || gatewayGot.length === 0 || Math.abs(median(gatewayGot) - median(pageSent)) > 0.3 * median(pageSent)) {
    failures.push(`want the gateway's cmd_vel rate to match the page's: page ${pageSent}, gateway ${gatewayGot}`)
}
if (!cloud.some((channel) => channel.rates.receivedPerSec > 5)) {
    failures.push("want robot/cloud0's ~10 msgs/s from zenoh in the gateway's samples")
}
for (const name of ["heartbeat_missed", "deadman_fired"]) {
    if (!lines.some((line) => line.src === "gateway" && line.kind === "flag" && line.name === name)) {
        failures.push(`want the gateway's ${name} flag`)
    }
}
if (!lines.some((line) => line.src === "page" && line.kind === "flag" && line.name === "gateway_tripped")) {
    failures.push("want the page's gateway_tripped flag in the gateway's file")
}
const unsorted = lines.filter((line) => line.src === "page" && line.clockSynced === false).length
console.log(`page lines without a synced clock: ${unsorted}`)
console.log(failures.length ? `FAIL\n${failures.join("\n")}` : `PASS (log: ${logFile})`)
Deno.exit(failures.length ? 1 : 0)
