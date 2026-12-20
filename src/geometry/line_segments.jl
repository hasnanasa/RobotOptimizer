"""
A straight-line movement between two points.
"""
struct LineSegment
    start::Point2
    finish::Point2

    function LineSegment(start::Point2, finish::Point2)
        all(isfinite, (real(start), imag(start), real(finish), imag(finish))) ||
            throw(ArgumentError("Segment coordinates must be finite."))

        new(start, finish)
    end
end

segment_length(segment::LineSegment) =
    abs(segment.finish - segment.start)
