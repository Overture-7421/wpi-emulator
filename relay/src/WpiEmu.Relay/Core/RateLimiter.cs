namespace WpiEmu.Relay.Core;

public sealed class TokenBucket
{
    private readonly double _ratePerSecond;
    private readonly double _capacity;
    private double _tokens;
    private DateTimeOffset _lastRefill;

    public TokenBucket(double ratePerSecond, DateTimeOffset now)
    {
        _ratePerSecond = Math.Max(1.0, ratePerSecond);
        _capacity = Math.Max(10.0, ratePerSecond);
        _tokens = _capacity;
        _lastRefill = now;
    }

    public bool TryConsume(DateTimeOffset now)
    {
        double elapsed = (now - _lastRefill).TotalSeconds;
        if (elapsed > 0)
        {
            _tokens = Math.Min(_capacity, _tokens + elapsed * _ratePerSecond);
            _lastRefill = now;
        }
        if (_tokens < 1.0) return false;
        _tokens -= 1.0;
        return true;
    }
}
