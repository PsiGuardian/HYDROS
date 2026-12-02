"""Local JSONL interoperability smoke test (Python standard library only)."""
import json
import pathlib
import subprocess
root = pathlib.Path(__file__).resolve().parents[1]
with subprocess.Popen(['node', str(root / 'integration-stdio.js')], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, encoding='utf-8') as p:
    def request(command, args=None, ident='read'):
        q = dict(version=1, id=ident, command=command, args=args or {})
        p.stdin.write(json.dumps(q, allow_nan=False, separators=(',', ':')) + '\n')
        p.stdin.flush()
        r = json.loads(p.stdout.readline())
        assert r['id'] == ident and r['version'] == 1, r
        if not r['ok']:
            raise RuntimeError(r['error'])
        return r['value']
    assert request('capabilities')['engineVersion'] == '1.0.0'
    request('transact', {'operations': [{'kind':'open','session':'stock','port':'matter','args':{'terrain':[{'materials':3}]}}]}, 'seed')
    operations = [{'kind':'call','session':'stock','command':'experiment','args':{'cell':0,'design':{'a':0,'b':1,'fraction':50,'porosity':.2,'aspect':1,'orientation':'parallel'}}}]
    first = request('transact', {'operations':operations}, 'experiment-1')
    assert request('transact', {'operations':operations}, 'experiment-1') == first
    assert request('receipt', {'transactionId':'experiment-1'}) == first
    assert request('read', {'session':'stock','command':'report'})['spentG'] == 120
    assert request('invoke', {'command':'validation.matter','args':request('read',{'session':'stock','command':'snapshot'})})['pass']
    cp = request('checkpoint')
    assert cp['format'] == 'hydros-session-v1'
    p.stdin.close()
    assert p.wait(timeout=10) == 0
print('Python JSONL interoperability: PASS')
