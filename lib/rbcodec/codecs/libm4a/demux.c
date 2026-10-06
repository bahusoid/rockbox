/*
 * ALAC (Apple Lossless Audio Codec) decoder
 * Copyright (c) 2005 David Hammerton
 * All rights reserved.
 *
 * This is the quicktime container demuxer.
 *
 * http://crazney.net/programs/itunes/alac.html
 *
 * Permission is hereby granted, free of charge, to any person
 * obtaining a copy of this software and associated documentation
 * files (the "Software"), to deal in the Software without
 * restriction, including without limitation the rights to use,
 * copy, modify, merge, publish, distribute, sublicense, and/or
 * sell copies of the Software, and to permit persons to whom the
 * Software is furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be
 * included in all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES
 * OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
 * NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT
 * HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY,
 * WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING
 * FROM, OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR
 * OTHER DEALINGS IN THE SOFTWARE.
 *
 */

//#define LOGF_ENABLE
//#define DEBUG

#include <string.h>
#include <inttypes.h>
#include <stdlib.h>

#include "codeclib.h"

#include "m4a.h"

#undef DEBUGF
#if defined(DEBUG)
#define DEBUGF qtmovie->stream->ci->debugf
#else
#define DEBUGF(...)
#endif

typedef struct
{
    stream_t *stream;
    demux_res_t *res;
} qtmovie_t;


static bool read_chunk_stsd(qtmovie_t *qtmovie, size_t chunk_len);

/* chunk handlers */
static void read_chunk_ftyp(qtmovie_t *qtmovie, size_t chunk_len)
{
    size_t size_remaining = chunk_len - 8;

    // filetype (supported ignore case values: m4a, m4b, mp42, 3gp6, qt, isom)
    char filetype[4];
    stream_read(qtmovie->stream, 4, filetype);
    size_remaining-=4;

    /* minor_ver = */ stream_read_uint32(qtmovie->stream);
    size_remaining-=4;

    /* compatible brands */
    while (size_remaining)
    {
        /* unused */
        /*fourcc_t cbrand =*/ stream_read_uint32(qtmovie->stream);
        size_remaining-=4;
    }
}

static uint32_t mp4ff_read_mp4_descr_length(stream_t* stream)
{
    uint8_t b;
    uint8_t numBytes = 0;
    uint32_t length = 0;

    do
    {
        b = stream_read_uint8(stream);
        numBytes++;
        length = (length << 7) | (b & 0x7F);
    } while ((b & 0x80) && numBytes < 4);

    return length;
}

/* The following function is based on mp4ff */
static bool read_chunk_esds(qtmovie_t *qtmovie, size_t chunk_len)
{
    uint8_t tag;
    uint32_t temp;

    (void)chunk_len;
    /* version and flags */
    temp=stream_read_uint32(qtmovie->stream);

    /* get and verify ES_DescrTag */
    tag = stream_read_uint8(qtmovie->stream);
    if (tag == 0x03)
    {
        /* read length */
        if (mp4ff_read_mp4_descr_length(qtmovie->stream) < 5 + 15)
        {
            return false;
        }
        /* skip 3 bytes */
        stream_skip(qtmovie->stream,3);
    } else {
        /* skip 2 bytes */
        stream_skip(qtmovie->stream,2);
    }

    /* get and verify DecoderConfigDescrTab */
    if (stream_read_uint8(qtmovie->stream) != 0x04)
    {
        return false;
    }

    /* read length */
    temp = mp4ff_read_mp4_descr_length(qtmovie->stream);
    if (temp < 13) return false;

    /* audioType = */  stream_read_uint8(qtmovie->stream);
    /* temp = */       stream_read_int32(qtmovie->stream);//0x15000414 ????
    /* maxBitrate = */ stream_read_int32(qtmovie->stream);
    /* avgBitrate = */ stream_read_int32(qtmovie->stream);

    /* get and verify DecSpecificInfoTag */
    if (stream_read_uint8(qtmovie->stream) != 0x05)
    {
        return false;
    }

    /* read length */
    qtmovie->res->codecdata_len = mp4ff_read_mp4_descr_length(qtmovie->stream);
    if (qtmovie->res->codecdata_len > MAX_CODECDATA_SIZE)
    {
        DEBUGF("codecdata too large (%d) in esds\n",
               (int)qtmovie->res->codecdata_len);
        return false;
    }

    stream_read(qtmovie->stream, qtmovie->res->codecdata_len, qtmovie->res->codecdata);

    /* will skip the remainder of the atom */
    return true;
}

/* Fragmented MP4/DASH segments may hold the audio sample description in
 * nested boxes (for example inside moof/traf) rather than in the normal moov
 * metadata. Read the actual box tree from qtmovie_read() instead of trying to
 * synthesize AAC config values in the codec layer.
 */
static bool read_dash_codecdata(qtmovie_t *qtmovie, size_t chunk_len)
{
    uint32_t box_end = stream_tell(qtmovie->stream) + chunk_len;
    uint32_t pos = stream_tell(qtmovie->stream);

    while (pos + 8 <= box_end) {
        uint32_t box_size = stream_read_uint32(qtmovie->stream);
        uint32_t box_type = stream_read_uint32(qtmovie->stream);
        uint32_t next_pos;

        if (box_size <= 8 || pos + box_size > box_end)
            break;

        next_pos = pos + box_size;

        if (box_type == MAKEFOURCC('e', 's', 'd', 's')) {
            if (read_chunk_esds(qtmovie, box_size)) {
                stream_seek(qtmovie->stream, box_end);
                return true;
            }
            stream_seek(qtmovie->stream, box_end);
            return false;
        }

        if (box_type == MAKEFOURCC('m', 'o', 'o', 'v') ||
            box_type == MAKEFOURCC('t', 'r', 'a', 'k') ||
            box_type == MAKEFOURCC('m', 'd', 'i', 'a') ||
            box_type == MAKEFOURCC('m', 'i', 'n', 'f') ||
            box_type == MAKEFOURCC('s', 't', 'b', 'l') ||
            box_type == MAKEFOURCC('s', 't', 's', 'd') ||
            box_type == MAKEFOURCC('m', 'p', '4', 'a') ||
            box_type == MAKEFOURCC('m', 'o', 'o', 'f') ||
            box_type == MAKEFOURCC('t', 'r', 'a', 'f')) {

            uint32_t child_pos = stream_tell(qtmovie->stream);
            if (read_dash_codecdata(qtmovie, box_size - 8)) {
                stream_seek(qtmovie->stream, box_end);
                return true;
            }
            stream_seek(qtmovie->stream, child_pos + box_size - 8);
        } else {
            stream_seek(qtmovie->stream, next_pos);
        }

        pos = stream_tell(qtmovie->stream);
    }

    stream_seek(qtmovie->stream, box_end);
    return false;
}

static bool read_chunk_stsd(qtmovie_t *qtmovie, size_t chunk_len)
{
    unsigned int i;
    int j;
    uint32_t numentries;
//    size_t size_remaining = chunk_len - 8;
    bool got_codec_data = false;
    (void)chunk_len;

    /* version */
    stream_read_uint8(qtmovie->stream);
//    size_remaining -= 1;
    /* flags */
    stream_read_uint8(qtmovie->stream);
    stream_read_uint8(qtmovie->stream);
    stream_read_uint8(qtmovie->stream);
//    size_remaining -= 3;

    numentries = stream_read_uint32(qtmovie->stream);
//    size_remaining -= 4;

    /* if (numentries != 1)
    {
        DEBUGF("only expecting one entry in sample description atom!\n");
        return false;
    } */

    for (i = 0; i < numentries; i++)
    {
        uint32_t entry_size;

        uint32_t entry_remaining;

        entry_size = stream_read_uint32(qtmovie->stream);
        qtmovie->res->format = stream_read_uint32(qtmovie->stream);
        DEBUGF("format: %c%c%c%c\n",SPLITFOURCC(qtmovie->res->format));
        entry_remaining = entry_size;
        entry_remaining -= 8;

        /* sound info: */

        /* reserved + data reference index + sound version + reserved */
        stream_skip(qtmovie->stream, 6 + 2 + 2 + 6);
        entry_remaining -= 6 + 2 + 2 + 6;

        qtmovie->res->num_channels = stream_read_uint16(qtmovie->stream);
        qtmovie->res->sound_sample_size = stream_read_uint16(qtmovie->stream);
        entry_remaining -= 4;

        /* packet size */
        stream_skip(qtmovie->stream, 2);
        qtmovie->res->sound_sample_rate = stream_read_uint32(qtmovie->stream);
        /* reserved size */
        stream_skip(qtmovie->stream, 2);
        entry_remaining -= 8;

        /* remaining is codec data */

        if (qtmovie->res->format==MAKEFOURCC('a','l','a','c')) {
          if (qtmovie->stream->ci->id3->codectype!=AFMT_MP4_ALAC) {
               return false;
          }

          /* 12 = audio format atom, 8 = padding */
          qtmovie->res->codecdata_len = entry_remaining + 12 + 8;
          if (qtmovie->res->codecdata_len > MAX_CODECDATA_SIZE)
          {
              DEBUGF("codecdata too large (%d) in stsd\n",
                      (int)qtmovie->res->codecdata_len);
              return false;
          }

          memset(qtmovie->res->codecdata, 0, qtmovie->res->codecdata_len);
          /* audio format atom */
#if 0
          /* The ALAC decoder skips these bytes, so there is no need to store them,
             and this code isn't endian/alignment safe */
          ((unsigned int*)qtmovie->res->codecdata)[0] = 0x0c000000;
          ((unsigned int*)qtmovie->res->codecdata)[1] = MAKEFOURCC('a','m','r','f');
          ((unsigned int*)qtmovie->res->codecdata)[2] = MAKEFOURCC('c','a','l','a');
#endif

          stream_read(qtmovie->stream,
                  entry_remaining,
                  ((char*)qtmovie->res->codecdata) + 12);
          entry_remaining -= entry_remaining;
          got_codec_data = true;

          if (entry_remaining)
              stream_skip(qtmovie->stream, entry_remaining);

        } else if (qtmovie->res->format==MAKEFOURCC('m','p','4','a')) {
          if (qtmovie->stream->ci->id3->codectype!=AFMT_MP4_AAC &&
              qtmovie->stream->ci->id3->codectype!=AFMT_MP4_AAC_HE) {
               return false;
          }

          size_t sub_chunk_len;
          fourcc_t sub_chunk_id;

          sub_chunk_len = stream_read_uint32(qtmovie->stream);
          if (sub_chunk_len <= 1 || sub_chunk_len > entry_remaining)
          {
              DEBUGF("strange size (%lu) for chunk inside mp4a\n",
                     (unsigned long)sub_chunk_len);
              return false;
          }

          sub_chunk_id = stream_read_uint32(qtmovie->stream);

          if (sub_chunk_id != MAKEFOURCC('e','s','d','s'))
          {
              DEBUGF("Expected esds chunk inside mp4a, found %c%c%c%c\n",SPLITFOURCC(sub_chunk_id));
              return false;
          }

          j=qtmovie->stream->ci->curpos+sub_chunk_len-8;
          if (read_chunk_esds(qtmovie,sub_chunk_len)) {
             if (j!=qtmovie->stream->ci->curpos) {
               DEBUGF("curpos=%ld, j=%d - Skipping %ld bytes\n",qtmovie->stream->ci->curpos,j,j-qtmovie->stream->ci->curpos);
               stream_skip(qtmovie->stream,j-qtmovie->stream->ci->curpos);
             }
             got_codec_data = true;
             entry_remaining-=sub_chunk_len;
          } else {
              DEBUGF("Error reading esds\n");
              return false;
          }

          DEBUGF("entry_remaining=%ld\n",(long)entry_remaining);
          stream_skip(qtmovie->stream,entry_remaining);

        } else if (qtmovie->res->format==MAKEFOURCC('f','r','e','e')) {
            /* Skip "filler" atom */
            stream_skip(qtmovie->stream,entry_remaining);
        } else {
            DEBUGF("expecting 'alac', 'mp4a' or 'free' data format, got %c%c%c%c\n",
                 SPLITFOURCC(qtmovie->res->format));
            return false;
        }
    }
    return got_codec_data;
}

static bool read_chunk_stts(qtmovie_t *qtmovie, size_t chunk_len)
{
    unsigned int i;
    uint32_t numentries;
    size_t size_remaining = chunk_len - 8;

    /* version */
    stream_read_uint8(qtmovie->stream);
    size_remaining -= 1;
    /* flags */
    stream_read_uint8(qtmovie->stream);
    stream_read_uint8(qtmovie->stream);
    stream_read_uint8(qtmovie->stream);
    size_remaining -= 3;

    numentries = stream_read_uint32(qtmovie->stream);
    size_remaining -= 4;

    qtmovie->res->num_time_to_samples = numentries;
    qtmovie->res->time_to_sample = malloc(numentries * sizeof(*qtmovie->res->time_to_sample));
    if (qtmovie->res->time_to_sample && numentries > 1)
    {
        //Make sure we leave space for at least 100 records in lookup table
        void* enough_mem = malloc(sizeof(*qtmovie->res->lookup_table)*100);
        if (!enough_mem)
        {
            free(qtmovie->res->time_to_sample);
            qtmovie->res->time_to_sample = NULL;
        }
        else
        {
            free(enough_mem);
        }
    }
    if (!qtmovie->res->time_to_sample)
    {
        qtmovie->res->time_to_sample_offset = stream_tell(qtmovie->stream);
        stream_skip(qtmovie->stream, size_remaining);
        DEBUGF("stts too large %ld, save time_to_sample_offset\n", size_remaining);
        return true;
    }

    DEBUGF("stts numentires %d, size: %ld\n", numentries, numentries * sizeof(*qtmovie->res->time_to_sample));
    for (i = 0; i < numentries; i++)
    {
        qtmovie->res->time_to_sample[i].sample_count = stream_read_uint32(qtmovie->stream);
        qtmovie->res->time_to_sample[i].sample_duration = stream_read_uint32(qtmovie->stream);
        size_remaining -= 8;
    }

    if (size_remaining)
    {
        DEBUGF("ehm, size remianing?\n");
        stream_skip(qtmovie->stream, size_remaining);
    }

    return true;
}

static bool read_chunk_stsz(qtmovie_t *qtmovie, size_t chunk_len)
{
    size_t size_remaining = chunk_len - 8;
    uint32_t numsizes;

    /* version */
    stream_read_uint8(qtmovie->stream);
    size_remaining -= 1;
    /* flags */
    stream_read_uint8(qtmovie->stream);
    stream_read_uint8(qtmovie->stream);
    stream_read_uint8(qtmovie->stream);
    size_remaining -= 3;

    /* default sample size */
    if (stream_read_uint32(qtmovie->stream) != 0)
    {
        DEBUGF("i was expecting variable samples sizes\n");
        stream_read_uint32(qtmovie->stream);
        size_remaining -= 4;
        return true;
    }
    size_remaining -= 4;

    numsizes = stream_read_uint32(qtmovie->stream);
    size_remaining -= 4;

    /* The sizes are not kept: build_seek_index() reads them from here. */
    qtmovie->res->num_sample_byte_sizes = numsizes;
    qtmovie->res->sample_byte_sizes_offset = stream_tell(qtmovie->stream);

    if (size_remaining)
    {
        stream_skip(qtmovie->stream, size_remaining);
    }

    return true;
}

static bool read_chunk_stsc(qtmovie_t *qtmovie, size_t chunk_len)
{
    uint32_t numentries;
    size_t size_remaining = chunk_len - 8;

    /* version + flags */
    stream_read_uint32(qtmovie->stream);
    size_remaining -= 4;

    numentries = stream_read_uint32(qtmovie->stream);
    size_remaining -= 4;

    qtmovie->res->num_sample_to_chunks = numentries;
    qtmovie->res->sample_to_chunk_offset = stream_tell(qtmovie->stream);
    if (size_remaining)
    {
        stream_skip(qtmovie->stream, size_remaining);
    }

    return true;
}

static bool read_chunk_stco(qtmovie_t *qtmovie, size_t chunk_len)
{
    size_t size_remaining = chunk_len - 8;

    /* version + flags */
    stream_read_uint32(qtmovie->stream);
    size_remaining -= 4;

    qtmovie->res->num_chunks = stream_read_uint32(qtmovie->stream);
    size_remaining -= 4;

    /* The offsets are not kept either: see build_seek_index(). */
    qtmovie->res->chunk_offset_offset = stream_tell(qtmovie->stream);

    if (size_remaining)
    {
        stream_skip(qtmovie->stream, size_remaining);
    }

    return true;
}

/* The seek index.
 *
 * The file says where each chunk starts (stco), how many frames each chunk
 * has (stsc) and how long each frame is (stsz).  Seeking to a frame needs
 * its offset, which is its chunk's plus the sizes of the frames before it
 * in the chunk.  Keeping the sizes takes four bytes a frame, and what the
 * chunk table is worth depends on who wrote the file: chunks are a third of
 * a second in some files and minutes in others.
 *
 * So neither is kept.  They are read through once when the file is opened,
 * to make two things:
 *  - lookup_table[], the first frame of each chunk that does not start
 *    where the chunk before it ended, which playback needs to step over
 *    the gap (see m4a_check_sample_offset()).  Usually that is the first
 *    chunk alone, but a file with another track among the audio has one
 *    for nearly every chunk.
 *  - seek_offsets[], the file offset of every seek_step'th frame.  The step
 *    is the smallest that the memory there is allows: one, so that a seek
 *    is exact, for a file short enough, and more for a longer one.  With
 *    48 KB to spare that is every frame up to 4 1/2 minutes of AAC, a third
 *    of a second for an hour and a second for 3 1/3 hours.
 *
 * Both are in one piece of memory, the offsets from its start and the gaps
 * from its end, since how many gaps there are is not known until the end.
 * Playback cannot do without the gaps, so when the two meet it is the
 * offsets that give way: every other one is dropped and the step doubles.
 * That stops when the gaps have half of the memory.  The gaps after that
 * are lost, and the file will not play properly past them.
 *
 * The three tables can be megabytes apart, and going from one to another
 * can cost a refill of the playback buffer.  So the two that have an entry
 * a chunk are read many entries at a time, into heap that is not yet in
 * use, and the sizes are read straight through between those. */

/* What to leave of the codec's heap for the decoder. */
#define SEEK_INDEX_RESERVE 8192
/* The first step is chosen to leave room for this many gaps. */
#define SEEK_GAPS_FIRST 64

#define BE32(p) (((uint32_t)(p)[0] << 24) | ((uint32_t)(p)[1] << 16) | \
                 ((uint32_t)(p)[2] << 8) | (uint32_t)(p)[3])

/* Up to want bytes of the file at pos, where they lie in the buffer.  They
 * are only good until the next call. */
static const unsigned char *index_peek(stream_t *stream, uint32_t pos,
                                       size_t want, size_t *got)
{
    if (!stream->ci->seek_buffer(pos))
    {
        *got = 0;
        return NULL;
    }
    return stream->ci->request_buffer(got, want);
}

/* Copy bytes of the file at pos to dst.  Returns how many there were. */
static size_t index_load(stream_t *stream, uint32_t pos, unsigned char *dst,
                         size_t bytes)
{
    size_t done = 0;

    while (done < bytes)
    {
        size_t got;
        size_t want = bytes - done > 16384 ? 16384 : bytes - done;
        const unsigned char *p = index_peek(stream, pos + done, want, &got);
        if (!p || !got)
            break;
        if (got > want)
            got = want;
        memcpy(dst + done, p, got);
        done += got;
    }
    return done;
}

/* Go through the sizes of n frames, big-endian at w: add them to *offset
 * and put the offset of every step'th frame in seek[], the next of them
 * being *to_next frames on.  The caller has seen that there is room.
 * Returns how many offsets that was.  This is where the time goes for a
 * long file, so it is kept small. */
static inline uint32_t index_run(const uint32_t *w, uint32_t n,
                                 uint32_t *offset, uint32_t *seek,
                                 uint32_t *to_next, uint32_t step)
{
    uint32_t *s = seek;
    uint32_t off = *offset;
    uint32_t t = *to_next;

    if (step == 1 && t == 0)
    {
        for (; n; n--)
        {
            *s++ = off;
            off += betoh32(*w++);
        }
    }
    else
    {
        while (n)
        {
            uint32_t m;
            if (t == 0)
            {
                *s++ = off;
                t = step;
            }
            m = t < n ? t : n;
            n -= m;
            t -= m;
            do
                off += betoh32(*w++);
            while (--m);
        }
    }
    *offset = off;
    *to_next = t;
    return s - seek;
}

/* How many stsc entries, of 12 bytes, to keep in scratch memory that also
 * has to hold stco entries, of 4. */
static uint32_t index_share(size_t scratch_size, uint32_t nstsc,
                            uint32_t nchunks)
{
    uint64_t sc_bytes = 12 * (uint64_t)nstsc;
    uint32_t n = scratch_size * sc_bytes / (sc_bytes + 4 * (uint64_t)nchunks)
                 / 12;
    if (n < 2)
        n = 2;                      /* an entry and the one after it */
    if (n > (scratch_size - 16) / 12)
        n = (scratch_size - 16) / 12;
    return n;
}

/* Go through the tables once, filling size bytes at block with
 * seek_offsets[] from the start and lookup_table[] from the end.  scratch
 * is for parts of the chunk tables.  Returns false if the file could not
 * be read. */
static bool seek_index_pass(qtmovie_t *qtmovie, void *block, size_t size,
                            unsigned char *scratch, size_t scratch_size)
{
    demux_res_t *res = qtmovie->res;
    stream_t *stream = qtmovie->stream;
    const uint32_t nframes = res->num_sample_byte_sizes;
    const uint32_t nchunks = res->num_chunks;
    const uint32_t nstsc = res->num_sample_to_chunks;
    const unsigned char *p;
    /* the scratch is shared out by how big the two tables are */
    unsigned char *const sc = scratch;
    const uint32_t sc_room = index_share(scratch_size, nstsc, nchunks);
    unsigned char *const co = scratch + sc_room * 12;
    const uint32_t co_room = (scratch_size - sc_room * 12) / 4;
    uint32_t sc_first = 0, sc_n = 0;
    uint32_t noffsets = 0, ioffset = 0;
    const unsigned char *sizes = NULL;
    size_t sizes_left = 0;
    uint32_t stsc_i = 0, per_chunk = 0, next_first = 1;
    uint32_t chunk, frame = 0, to_next = 0, index = 0;
    uint32_t step = res->seek_step;
    uint32_t prev_end = 0xffffffff;
    uint32_t *seek = block;
    sample_offset_t *gaps_end = (sample_offset_t *)((char *)block + size);
    sample_offset_t *gap = gaps_end, *g;

    for (chunk = 1; chunk <= nchunks && frame < nframes; chunk++)
    {
        uint32_t offset, k;

        /* how many frames this chunk has */
        while (chunk >= next_first && stsc_i < nstsc)
        {
            /* this entry and, for where it ends, the one after it */
            uint32_t last = stsc_i + 1 < nstsc ? stsc_i + 1 : stsc_i;
            if (stsc_i < sc_first || last >= sc_first + sc_n)
            {
                uint32_t n = nstsc - stsc_i;
                if (n > sc_room)
                    n = sc_room;
                sc_n = index_load(stream,
                                  res->sample_to_chunk_offset + 12 * stsc_i,
                                  sc, 12 * n) / 12;
                sc_first = stsc_i;
                if (last >= sc_first + sc_n)
                    return false;
                sizes_left = 0;
            }
            p = sc + 12 * (stsc_i - sc_first);
            per_chunk = BE32(p + 4);
            next_first = ++stsc_i < nstsc ? BE32(p + 12) : 0xffffffff;
        }

        /* where it starts */
        if (ioffset == noffsets)
        {
            uint32_t n = nchunks - (chunk - 1);
            if (n > co_room)
                n = co_room;
            noffsets = index_load(stream,
                                  res->chunk_offset_offset + 4 * (chunk - 1),
                                  co, 4 * n) / 4;
            if (!noffsets)
                return false;
            ioffset = 0;
            sizes_left = 0;
        }
        offset = BE32(co + 4 * ioffset);
        ioffset++;

        if (offset != prev_end)
        {
            /* a gap: make room for it if there is none, until the gaps
             * have half of the memory */
            while ((char *)(gap - 1) < (char *)&seek[index] && index > 1 &&
                   (size_t)((char *)gaps_end - (char *)gap) < size / 2)
            {
                for (k = 0; 2 * k < index; k++)
                    seek[k] = seek[2 * k];
                index = k;
                step *= 2;
                to_next = (step - frame % step) % step;
            }
            if ((char *)(gap - 1) >= (char *)&seek[index])
            {
                gap--;
                gap->sample = frame;
                gap->offset = offset;
            }
            else
            {
                DEBUGF("no memory for the gap at frame %lu\n",
                       (unsigned long)frame);
            }
        }

        for (k = 0; k < per_chunk && frame < nframes; )
        {
            uint32_t aligned[64];
            const uint32_t *w;
            uint32_t n, room, wrote;

            room = ((char *)gap - (char *)&seek[index]) / sizeof(*seek);
            if (to_next == 0 && room == 0)
            {
                /* an offset is due and there is nowhere to put it: make
                 * the index half as fine, or go without */
                if (index > 1)
                {
                    uint32_t j;
                    for (j = 0; 2 * j < index; j++)
                        seek[j] = seek[2 * j];
                    index = j;
                    step *= 2;
                    to_next = (step - frame % step) % step;
                }
                else
                {
                    to_next = step;
                }
                continue;
            }

            if (sizes_left < 4)
            {
                n = nframes - frame;
                if (n > 1024)
                    n = 1024;
                sizes = index_peek(stream,
                                   res->sample_byte_sizes_offset + 4 * frame,
                                   4 * n, &sizes_left);
                if (!sizes || sizes_left < 4)
                    return false;
            }

            /* as many frames as are here and have room for their offsets */
            n = per_chunk - k;
            if (n > nframes - frame)
                n = nframes - frame;
            if (n > sizes_left / 4)
                n = sizes_left / 4;
            if (room == 0)
            {
                if (n > to_next)
                    n = to_next;
            }
            else if (n / step >= room)
            {
                n = room * step;
            }
            if ((uintptr_t)sizes & 3)
            {
                if (n > sizeof(aligned) / sizeof(aligned[0]))
                    n = sizeof(aligned) / sizeof(aligned[0]);
                memcpy(aligned, sizes, 4 * n);
                w = aligned;
            }
            else
            {
                w = (const uint32_t *)sizes;
            }
            wrote = index_run(w, n, &offset, &seek[index], &to_next, step);
            index += wrote;
            sizes += 4 * n;
            sizes_left -= 4 * n;
            frame += n;
            k += n;
        }
        prev_end = offset;
    }

    /* the gaps were put in last to first */
    res->num_lookup_table = gaps_end - gap;
    res->lookup_table = gap;
    for (g = gaps_end - 1; gap < g; gap++, g--)
    {
        sample_offset_t t = *gap;
        *gap = *g;
        *g = t;
    }
    res->seek_offsets = seek;
    res->num_seek_offsets = index;
    res->seek_step = step;
    return true;
}

static bool build_seek_index(qtmovie_t *qtmovie)
{
    demux_res_t *res = qtmovie->res;
    int32_t resume_at = stream_tell(qtmovie->stream);
    const uint32_t nframes = res->num_sample_byte_sizes;
    const uint32_t nchunks = res->num_chunks;
    uint32_t entries, gaps;
    size_t size, scratch_size, tables;
    unsigned char *scratch;
    void *block;

    res->seek_offsets = NULL;
    res->num_seek_offsets = 0;
    res->seek_step = 1;
    res->lookup_table = NULL;
    res->num_lookup_table = 0;

    if (!nframes || !nchunks || !res->num_sample_to_chunks)
        return true;                    /* nothing to seek in */

    /* What there is, or what every frame and every chunk would take. */
    codec_malloc_spare(&size);
    size = size > SEEK_INDEX_RESERVE + 1024 ? size - SEEK_INDEX_RESERVE
                                            : 1024;
    /* Chunk tables too big for what is left over as scratch memory get up
     * to an eighth of the index's, to be read in fewer pieces. */
    tables = nchunks < size / 4 && res->num_sample_to_chunks < size / 12
             ? 4 * nchunks + 12 * res->num_sample_to_chunks : size;
    if (tables > SEEK_INDEX_RESERVE)
    {
        tables -= SEEK_INDEX_RESERVE;
        size -= tables < size / 8 ? tables : size / 8;
    }
    if (nframes < size / sizeof(uint32_t) &&
        nchunks < size / sizeof(sample_offset_t) &&
        nframes * sizeof(uint32_t) + nchunks * sizeof(sample_offset_t) < size)
    {
        size = nframes * sizeof(uint32_t) + nchunks * sizeof(sample_offset_t);
    }
    size &= ~(sizeof(sample_offset_t) - 1);
    block = malloc(size);
    scratch = codec_malloc_spare(&scratch_size);
    if (!block || scratch_size < 256)
    {
        DEBUGF("no memory for the seek index\n");
        return false;
    }

    /* The smallest step whose offsets fit beside a few gaps. */
    gaps = nchunks < SEEK_GAPS_FIRST ? nchunks : SEEK_GAPS_FIRST;
    entries = (size - gaps * sizeof(sample_offset_t)) / sizeof(uint32_t);
    res->seek_step = (nframes + entries - 1) / entries;

    if (!seek_index_pass(qtmovie, block, size, scratch, scratch_size) ||
        !res->num_lookup_table ||
        !res->num_seek_offsets)
    {
        DEBUGF("cannot read the tables for the seek index\n");
        return false;
    }
    DEBUGF("seek index: %lu offsets, a frame in %lu, and %lu gaps\n",
           (unsigned long)res->num_seek_offsets,
           (unsigned long)res->seek_step,
           (unsigned long)res->num_lookup_table);

    stream_seek(qtmovie->stream, resume_at);
    return true;
}

static bool read_chunk_stbl(qtmovie_t *qtmovie, size_t chunk_len)
{
    size_t size_remaining = chunk_len - 8;

    while (size_remaining)
    {
        size_t sub_chunk_len;
        fourcc_t sub_chunk_id;

        sub_chunk_len = stream_read_uint32(qtmovie->stream);
        if (sub_chunk_len <= 1 || sub_chunk_len > size_remaining)
        {
            DEBUGF("strange size (%lu) for chunk inside stbl\n",
                   (unsigned long)sub_chunk_len);
            return false;
        }

        sub_chunk_id = stream_read_uint32(qtmovie->stream);

        switch (sub_chunk_id)
        {
        case MAKEFOURCC('s','t','s','d'):
            if (!read_chunk_stsd(qtmovie, sub_chunk_len)) {
               return false;
            }
            break;
        case MAKEFOURCC('s','t','t','s'):
            if (!read_chunk_stts(qtmovie, sub_chunk_len))
            {
               return false;
            }
            break;
        case MAKEFOURCC('s','t','s','z'):
            if (!read_chunk_stsz(qtmovie, sub_chunk_len))
            {
               return false;
            }
            break;
        case MAKEFOURCC('s','t','s','c'):
            if (!read_chunk_stsc(qtmovie, sub_chunk_len))
            {
               return false;
            }
            break;
        case MAKEFOURCC('s','t','c','o'):
            if (!read_chunk_stco(qtmovie, sub_chunk_len))
            {
               return false;
            }
            break;
        default:
            /*DEBUGF("(stbl) unknown chunk id: %c%c%c%c\n",
                   SPLITFOURCC(sub_chunk_id));*/
            stream_skip(qtmovie->stream, sub_chunk_len - 8);
        }

        size_remaining -= sub_chunk_len;
    }

    return build_seek_index(qtmovie);
}

static bool read_chunk_minf(qtmovie_t *qtmovie, size_t chunk_len)
{
    size_t size_remaining = chunk_len - 8;
    if (qtmovie->res->codecdata_len > 0)
    {
        stream_skip(qtmovie->stream, size_remaining);
        return true;
    }

    while (size_remaining)
    {
        size_t sub_chunk_len;
        fourcc_t sub_chunk_id;

        sub_chunk_len = stream_read_uint32(qtmovie->stream);

        if (sub_chunk_len <= 1 || sub_chunk_len > size_remaining)
        {
            DEBUGF("strange size (%lu) for chunk inside minf\n",
                   (unsigned long)sub_chunk_len);
            return false;
        }

        sub_chunk_id = stream_read_uint32(qtmovie->stream);

        switch (sub_chunk_id)
        {
        case MAKEFOURCC('s','m','h','d'):
            if (sub_chunk_len != 16)
            {
                DEBUGF("unexpected sound header size: %ld\n", (long)sub_chunk_len);
                return false;
            }
            stream_skip(qtmovie->stream, sub_chunk_len - 8);
            break;
        case MAKEFOURCC('s','t','b','l'):
            if (!read_chunk_stbl(qtmovie, sub_chunk_len)) {
                return false;
            }
            break;
        default:
            /* minf contains other atoms before/after stbl (e.g. dinf) and we
             * must not skip the whole container just because smhd is not first.
             */
            stream_skip(qtmovie->stream, sub_chunk_len - 8);
            break;
        }

        size_remaining -= sub_chunk_len;
    }
    return true;
}

static bool read_chunk_mdia(qtmovie_t *qtmovie, size_t chunk_len)
{
    size_t size_remaining = chunk_len - 8;

    while (size_remaining)
    {
        size_t sub_chunk_len;
        fourcc_t sub_chunk_id;

        sub_chunk_len = stream_read_uint32(qtmovie->stream);
        if (sub_chunk_len <= 1 || sub_chunk_len > size_remaining)
        {
            DEBUGF("strange size (%lu) for chunk inside mdia\n",
                   (unsigned long)sub_chunk_len);
            return false;
        }

        sub_chunk_id = stream_read_uint32(qtmovie->stream);

        switch (sub_chunk_id)
        {
        case MAKEFOURCC('m','i','n','f'):
            if (!read_chunk_minf(qtmovie, sub_chunk_len)) {
               return false;
            }
            break;
        default:
            /*DEBUGF("(mdia) unknown chunk id: %c%c%c%c\n",
                   SPLITFOURCC(sub_chunk_id));*/
            stream_skip(qtmovie->stream, sub_chunk_len - 8);
            break;
        }

        size_remaining -= sub_chunk_len;
    }
    return true;
}

/* 'trak' - a movie track - contains other atoms */
static bool read_chunk_trak(qtmovie_t *qtmovie, size_t chunk_len)
{
    size_t size_remaining = chunk_len - 8;

    while (size_remaining)
    {
        size_t sub_chunk_len;
        fourcc_t sub_chunk_id;

        sub_chunk_len = stream_read_uint32(qtmovie->stream);
        if (sub_chunk_len <= 1 || sub_chunk_len > size_remaining)
        {
            DEBUGF("strange size (%lu) for chunk inside trak\n",
                   (unsigned long)sub_chunk_len);
            return false;
        }

        sub_chunk_id = stream_read_uint32(qtmovie->stream);

        switch (sub_chunk_id)
        {
        case MAKEFOURCC('m','d','i','a'):
            if (!read_chunk_mdia(qtmovie, sub_chunk_len)) {
               return false;
            }
            break;
        default:
            /*DEBUGF("(trak) unknown chunk id: %c%c%c%c\n",
                    SPLITFOURCC(sub_chunk_id));*/
            stream_skip(qtmovie->stream, sub_chunk_len - 8);
            break;
        }

        size_remaining -= sub_chunk_len;
    }
    return true;
}

/* 'moov' movie atom - contains other atoms */
static bool read_chunk_moov(qtmovie_t *qtmovie, size_t chunk_len)
{
    size_t size_remaining = chunk_len - 8;

    while (size_remaining)
    {
        size_t sub_chunk_len;
        fourcc_t sub_chunk_id;

        sub_chunk_len = stream_read_uint32(qtmovie->stream);
        if (sub_chunk_len <= 1 || sub_chunk_len > size_remaining)
        {
            DEBUGF("strange size (%lu) for chunk inside moov\n",
                   (unsigned long)sub_chunk_len);
            return false;
        }

        sub_chunk_id = stream_read_uint32(qtmovie->stream);

        switch (sub_chunk_id)
        {
        case MAKEFOURCC('t','r','a','k'):
            if (!read_chunk_trak(qtmovie, sub_chunk_len)) {
               return false;
            }
            break;
        default:
            /*DEBUGF("(moov) unknown chunk id: %c%c%c%c\n",
                    SPLITFOURCC(sub_chunk_id));*/
            stream_skip(qtmovie->stream, sub_chunk_len - 8);
            break;
        }

        size_remaining -= sub_chunk_len;
    }
    return true;
}

static void read_chunk_mdat(qtmovie_t *qtmovie, size_t chunk_len)
{
    size_t size_remaining = chunk_len - 8;

    qtmovie->res->mdat_len = size_remaining;
}

int stream_next_mdat(stream_t *file, demux_res_t *demux_res)
{
    qtmovie_t qtmovie;

    /* construct the stream */
    qtmovie.stream = file;
    qtmovie.res = demux_res;

    /* read the chunks */
    while (1)
    {
        size_t chunk_len;
        fourcc_t chunk_id;

        chunk_len = stream_read_uint32(qtmovie.stream);
        if (stream_eof(qtmovie.stream))
        {
            return 0;
        }

        if (chunk_len == 1)
        {
            //DEBUGF("need 64bit support\n");
            return 0;
        }
        chunk_id = stream_read_uint32(qtmovie.stream);

        //qtmovie.stream->ci->debugf("Found a chunk %c%c%c%c, length=%d\n",SPLITFOURCC(chunk_id),chunk_len);
        switch (chunk_id)
        {
        case MAKEFOURCC('m','d','a','t'):
            /* There can be empty mdats before the real one. If so, skip them */
            if (chunk_len == 8)
                break;
            read_chunk_mdat(&qtmovie, chunk_len);
            qtmovie.res->mdat_offset = stream_tell(qtmovie.stream);
            return 1;
            break;
        default:
            //qtmovie.stream->ci->debugf("Unknown chunk id: %c%c%c%c, length=%d\n",SPLITFOURCC(chunk_id),chunk_len);
            //DEBUGF("(top) unknown chunk id: %c%c%c%c\n",SPLITFOURCC(chunk_id));
            stream_skip(qtmovie.stream, chunk_len - 8);
            break;
        }
    }
    return 0;
}

int qtmovie_read(stream_t *file, demux_res_t *demux_res)
{
    qtmovie_t qtmovie;

    /* construct the stream */
    qtmovie.stream = file;
    qtmovie.res = demux_res;

    /* read the chunks */
    while (1)
    {
        size_t chunk_len;
        fourcc_t chunk_id;

        chunk_len = stream_read_uint32(qtmovie.stream);
        if (stream_eof(qtmovie.stream))
        {
            if(qtmovie.res->mdat_offset == 0 || qtmovie.res->format == 0)
                return 0;
            stream_seek(qtmovie.stream, qtmovie.res->mdat_offset);
            return 1;
        }

        if (chunk_len == 1)
        {
            //DEBUGF("need 64bit support\n");
            return 0;
        }
        chunk_id = stream_read_uint32(qtmovie.stream);

        //DEBUGF("Found a chunk %c%c%c%c, length=%d\n",SPLITFOURCC(chunk_id),chunk_len);
        switch (chunk_id)
        {
        case MAKEFOURCC('f','t','y','p'):
            read_chunk_ftyp(&qtmovie, chunk_len);
            break;
        case MAKEFOURCC('m','o','o','v'):
            if (!read_chunk_moov(&qtmovie, chunk_len)) {
               return 0;
            }
            break;
        //DASH
        case MAKEFOURCC('s','i','d','x'):
            demux_res->sidx_box_start = stream_tell(qtmovie.stream) - 8;
            //fallthrough
        case MAKEFOURCC('m','o','o','f'):
            demux_res->is_dash = true;
            stream_skip(qtmovie.stream, chunk_len - 8);
            break;
        case MAKEFOURCC('t','r','a','f'):
            /* Process track fragment atoms to detect AAC-HE */
            if (qtmovie.res->codecdata_len == 0)
                read_dash_codecdata(&qtmovie, chunk_len);
            break;

        case MAKEFOURCC('m','d','a','t'):
            /* There can be empty mdats before the real one. If so, skip them */
            if (chunk_len == 8)
                break;
            read_chunk_mdat(&qtmovie, chunk_len);
            qtmovie.res->mdat_offset=stream_tell(qtmovie.stream);
            /* If we've already seen the format, assume there's nothing
               interesting after the mdat chunk (the file is "streamable").
               This avoids having to seek, which might cause rebuffering. */
            if(qtmovie.res->format > 0 || (qtmovie.res->is_dash && qtmovie.res->codecdata_len > 0))
                return 1;
            stream_skip(qtmovie.stream, chunk_len - 8);
            break;

            /*  these following atoms can be skipped !!!! */
        // case MAKEFOURCC('f','r','e','e'):
        //     stream_skip(qtmovie.stream, chunk_len - 8);
        //     break;
        default:
            //qtmovie.stream->ci->debugf("Unknown chunk id: %c%c%c%c, length=%d\n",SPLITFOURCC(chunk_id),chunk_len);
            //DEBUGF("(top) unknown chunk id: %c%c%c%c\n",SPLITFOURCC(chunk_id));
            stream_skip(qtmovie.stream, chunk_len - 8);
            break;
        }

    }
    return 0;
}