const fs = require('fs');
const mem = Buffer.alloc(0x800000);
fs.readFileSync(process.argv[2]).copy(mem, 0x10000);
const r = new Int32Array(32);
r[2] = 0x7f0000;
r[3] = parseInt(process.argv[4], 16);
let pc = parseInt(process.argv[3], 16), count = 0;
const sign = (value, bits) => value << (32 - bits) >> (32 - bits);
const u = value => value >>> 0;

while (pc !== 0) {
    if (++count > 150000000) throw Error(`instruction limit at ${pc.toString(16)}`);
    const ins = mem.readUInt32LE(pc), op = ins & 127, f = ins >>> 12 & 7;
    let rd = ins >>> 7 & 31, a = ins >>> 15 & 31, b = ins >>> 20 & 31;
    const hi = ins >>> 25;
    let next = pc + 4, v = 0, addr, imm;
    switch (op) {
    case 0x37: v = ins & 0xfffff000; break;
    case 0x17: v = pc + (ins & 0xfffff000); break;
    case 0x6f:
        imm = sign(((ins >>> 31) << 20) | ((ins >>> 21 & 1023) << 1) |
                   ((ins >>> 20 & 1) << 11) | ((ins >>> 12 & 255) << 12), 21);
        v = next; next = pc + imm; break;
    case 0x67: v = next; next = (r[a] + (ins >> 20)) & ~1; break;
    case 0x63:
        imm = sign(((ins >>> 31) << 12) | ((ins >>> 25 & 63) << 5) |
                   ((ins >>> 8 & 15) << 1) | ((ins >>> 7 & 1) << 11), 13);
        if ((f === 0 && r[a] === r[b]) || (f === 1 && r[a] !== r[b]) ||
            (f === 4 && r[a] < r[b]) || (f === 5 && r[a] >= r[b]) ||
            (f === 6 && u(r[a]) < u(r[b])) || (f === 7 && u(r[a]) >= u(r[b]))) next = pc + imm;
        rd = 0; break;
    case 0x03:
        addr = u(r[a] + (ins >> 20));
        if (f === 0) v = mem.readInt8(addr);
        else if (f === 1) v = mem.readInt16LE(addr);
        else if (f === 2) v = mem.readInt32LE(addr);
        else if (f === 4) v = mem.readUInt8(addr);
        else if (f === 5) v = mem.readUInt16LE(addr);
        else throw Error('unsupported load');
        break;
    case 0x23:
        imm = sign(((ins >>> 25) << 5) | (ins >>> 7 & 31), 12);
        addr = u(r[a] + imm);
        if (f === 0) mem.writeUInt8(r[b] & 255, addr);
        else if (f === 1) mem.writeUInt16LE(r[b] & 65535, addr);
        else if (f === 2) mem.writeInt32LE(r[b], addr);
        else throw Error('unsupported store');
        rd = 0; break;
    case 0x13:
        imm = ins >> 20;
        if (f === 0) v = r[a] + imm;
        else if (f === 2) v = +(r[a] < imm);
        else if (f === 3) v = +(u(r[a]) < u(imm));
        else if (f === 4) v = r[a] ^ imm;
        else if (f === 6) v = r[a] | imm;
        else if (f === 7) v = r[a] & imm;
        else if (f === 1) v = r[a] << (ins >>> 20 & 31);
        else if (f === 5) v = hi === 32 ? r[a] >> (ins >>> 20 & 31) : r[a] >>> (ins >>> 20 & 31);
        break;
    case 0x33:
        if (hi === 1) {
            const x = r[a], y = r[b], X = BigInt(x), Y = BigInt(y), UX = BigInt(u(x)), UY = BigInt(u(y));
            if (f === 0) v = Math.imul(x, y);
            else if (f === 1) v = Number(BigInt.asIntN(32, (X * Y) >> 32n));
            else if (f === 2) v = Number(BigInt.asIntN(32, (X * UY) >> 32n));
            else if (f === 3) v = Number(BigInt.asIntN(32, (UX * UY) >> 32n));
            else if (f === 4) v = y === 0 ? -1 : (x === -2147483648 && y === -1 ? x : Math.trunc(x / y));
            else if (f === 5) v = y === 0 ? -1 : Math.trunc(u(x) / u(y));
            else if (f === 6) v = y === 0 ? x : (x === -2147483648 && y === -1 ? 0 : x % y);
            else if (f === 7) v = y === 0 ? x : u(x) % u(y);
        } else if (f === 0) v = hi === 32 ? r[a] - r[b] : r[a] + r[b];
        else if (f === 1) v = r[a] << (r[b] & 31);
        else if (f === 2) v = +(r[a] < r[b]);
        else if (f === 3) v = +(u(r[a]) < u(r[b]));
        else if (f === 4) v = r[a] ^ r[b];
        else if (f === 5) v = hi === 32 ? r[a] >> (r[b] & 31) : r[a] >>> (r[b] & 31);
        else if (f === 6) v = r[a] | r[b];
        else if (f === 7) v = r[a] & r[b];
        break;
    default: throw Error(`unsupported opcode ${op.toString(16)} at ${pc.toString(16)}`);
    }
    if (rd) r[rd] = v;
    pc = u(next);
}
console.log(`result: ${r[10]}, instructions: ${count}`);
process.exit(r[10]);
