#!/usr/bin/env bash
# Create a small private certificate authority (CA) and a server certificate for
# ThingsBoard's MQTT-over-TLS port. Development only.
#
#   certs/ca.pem          the CA certificate: the robot uses it to verify the server
#   certs/server.pem      ThingsBoard's certificate (valid for localhost / 127.0.0.1)
#   certs/server_key.pem  ThingsBoard's private key
#
# Usage:  ./gen_certs.sh            (from the thingsboard/ folder)
#         ./gen_certs.sh myhost     (extra host name, e.g. your VM's name)
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p certs
cd certs
EXTRA_HOST="${1:-}"

SAN="DNS:localhost,IP:127.0.0.1,DNS:thingsboard-ce"
if [ -n "$EXTRA_HOST" ]; then SAN="$SAN,DNS:$EXTRA_HOST"; fi

# config files (work with both OpenSSL and macOS LibreSSL)
cat > ca.cnf <<EOF
[req]
distinguished_name = dn
x509_extensions = v3_ca
prompt = no
[dn]
CN = delivery-robot-iot dev CA
[v3_ca]
basicConstraints = critical, CA:TRUE
keyUsage = critical, keyCertSign, cRLSign
subjectKeyIdentifier = hash
authorityKeyIdentifier = keyid:always
EOF

cat > server_ext.cnf <<EOF
basicConstraints = CA:FALSE
keyUsage = critical, digitalSignature, keyEncipherment
extendedKeyUsage = serverAuth
subjectAltName = $SAN
subjectKeyIdentifier = hash
authorityKeyIdentifier = keyid, issuer
EOF

echo "1/3 CA"
openssl req -x509 -new -nodes -newkey rsa:2048 -sha256 -days 825 \
  -keyout ca_key.pem -out ca.pem -config ca.cnf

echo "2/3 server key + certificate request"
openssl req -new -nodes -newkey rsa:2048 -sha256 \
  -keyout server_key.pem -out server.csr -subj "/CN=localhost"

echo "3/3 server certificate signed by the CA ($SAN)"
openssl x509 -req -in server.csr -CA ca.pem -CAkey ca_key.pem -CAcreateserial \
  -out server.pem -days 825 -sha256 -extfile server_ext.cnf

# the ThingsBoard container runs as a non-root user and must be able to read these
chmod 644 server.pem server_key.pem ca.pem
rm -f server.csr ca.srl ca.cnf server_ext.cnf
echo "done: $(pwd)"
openssl x509 -in server.pem -noout -subject -ext subjectAltName 2>/dev/null || true
