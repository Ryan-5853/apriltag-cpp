"""Print fresh coordinates as SSE events arrive (no polling or image transfer)."""
import argparse
import json
import urllib.request


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--url', default='http://192.168.31.169:5000')
    args = parser.parse_args()
    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))
    with opener.open(args.url.rstrip('/')+'/api/coordinates/stream', timeout=10) as response:
        for line in response:
            if line.startswith(b'data: '):
                result = json.loads(line[6:])
                print(json.dumps(result, ensure_ascii=False), flush=True)


if __name__ == '__main__':
    main()
