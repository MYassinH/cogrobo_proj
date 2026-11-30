using System;
using System.IO;
using System.Net.Security;
using System.Net.Sockets;
using System.Security.Cryptography;
using System.Text;
using System.Threading;
using UnityEngine;

[Serializable] public class QuestPairing
{
    public string host = "127.0.0.1", certificateSha256 = "", token = "";
    public int port = 15110;
}

public sealed class QuestConnection : IDisposable
{
    readonly object gate = new object();
    readonly QuestPairing config;
    Thread thread;
    volatile bool running;
    TcpClient client;
    string latest, latestVideo, command;
    readonly string role;
    public volatile string Status = "Disconnected";
    public int Generation;
    public QuestConnection(QuestPairing config, string role = "headset") { this.config = config; this.role = role; }
    public void Start() { running = true; thread = new Thread(Loop) { IsBackground = true }; thread.Start(); }
    public string TakeState() { lock (gate) { string s = latest; latest = null; return s; } }
    public string TakeVideo() { lock (gate) { string s = latestVideo; latestVideo = null; return s; } }
    public void SetCommand(string json) { lock (gate) command = json; }
    public void ClearCommand() { lock (gate) command = null; }
    public void Dispose() { running = false; client?.Close(); thread?.Join(1500); }
    bool Validate(object sender, System.Security.Cryptography.X509Certificates.X509Certificate cert,
        System.Security.Cryptography.X509Certificates.X509Chain chain, SslPolicyErrors errors)
    {
        if (cert == null || config.certificateSha256.Length != 64) return false;
        using (SHA256 hash = SHA256.Create())
            return BitConverter.ToString(hash.ComputeHash(cert.GetRawCertData())).Replace("-", "")
                .Equals(config.certificateSha256, StringComparison.OrdinalIgnoreCase);
    }
    void Loop()
    {
        while (running)
        {
            try
            {
                Status = "Connecting";
                ClearCommand();
                using (client = new TcpClient())
                {
                    if (!client.ConnectAsync(config.host, config.port).Wait(3000)) throw new IOException("Connect timeout");
                    client.NoDelay = true;
                    using (SslStream stream = new SslStream(client.GetStream(), false, Validate))
                    {
                        stream.ReadTimeout = 150;
                        stream.WriteTimeout = 1000;
                        stream.AuthenticateAsClient(config.host);
                        Write(stream, "{\"token\":\"" + config.token + "\",\"role\":\"" + role + "\"}");
                        Status = "Connected";
                        Interlocked.Increment(ref Generation);
                        string pending = "";
                        byte[] bytes = new byte[16384];
                        while (running)
                        {
                            try
                            {
                                int count = stream.Read(bytes, 0, bytes.Length);
                                if (count == 0) break;
                                pending += Encoding.UTF8.GetString(bytes, 0, count);
                                if (pending.Length > 2097152) throw new InvalidDataException("Packet too large");
                                int index;
                                while ((index = pending.IndexOf('\n')) >= 0)
                                {
                                    string line = pending.Substring(0, index);
                                    pending = pending.Substring(index + 1);
                                    lock (gate)
                                    {
                                        if (line.Contains("\"type\":\"video\"")) latestVideo = line;
                                        else latest = line;
                                    }
                                }
                            }
                            catch (IOException error)
                            {
                                if (!(error.InnerException is SocketException socket) || socket.SocketErrorCode != SocketError.TimedOut) throw;
                            }
                            string send;
                            lock (gate) { send = command; command = null; }
                            if (send != null) Write(stream, send);
                        }
                    }
                }
            }
            catch (Exception) { Status = "Disconnected / pairing or connection required"; }
            ClearCommand();
            lock (gate) { latest = null; latestVideo = null; }
            for (int i = 0; running && i < 10; i++) Thread.Sleep(100);
        }
    }
    static void Write(Stream stream, string json)
    {
        byte[] bytes = Encoding.UTF8.GetBytes(json + "\n");
        stream.Write(bytes, 0, bytes.Length);
    }
}
