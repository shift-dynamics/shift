#include "shift/core/terrain/tiff.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>

#include <tiffio.h>

namespace shift {
namespace core {
namespace terrain {

/* an IEEE 754 half precision (16 bit) float */
static double HalfToDouble(uint16_t h) {
  const int exponent = (h >> 10) & 0x1f;
  const int mantissa = h & 0x3ff;
  double value;
  if(exponent == 0) { // zero or subnormal
    value = std::ldexp(double(mantissa), -24);
  } else if(exponent == 31) { // infinity or NaN
    value = mantissa ? std::nan("") : INFINITY;
  } else {
    value = std::ldexp(double(mantissa | 0x400), exponent - 25);
  }
  return (h & 0x8000) ? -value : value;
}

/* the sample at p, of bits bits */
static double SampleValue(const uint8_t* p, int bits, bool is_float,
                          bool is_signed) {
  double value = 0.0;
  if(is_float && bits == 16) {
    uint16_t u;
    std::memcpy(&u, p, 2);
    value = HalfToDouble(u);
  } else if(is_float && bits == 32) {
    float f;
    std::memcpy(&f, p, 4);
    value = f;
  } else if(is_float) {
    std::memcpy(&value, p, 8);
  } else if(bits == 8) {
    value = is_signed ? int8_t(*p) : *p;
  } else if(bits == 16) {
    uint16_t u;
    std::memcpy(&u, p, 2);
    value = is_signed ? double(int16_t(u)) : u;
  } else {
    uint32_t u;
    std::memcpy(&u, p, 4);
    value = is_signed ? double(int32_t(u)) : u;
  }
  return value;
}

/* the extender of the tags of libtiff before ExtendTags */
static TIFFExtendProc previous_extender = nullptr;

/* GDAL's no data value, which libtiff reads only once it knows the tag, as
GDAL defines it */
static void ExtendTags(TIFF* tiff) {
  static const TIFFFieldInfo info[] = {
    {TIFFTAG_GDAL_NODATA, -1, -1, TIFF_ASCII, FIELD_CUSTOM, 1, 0,
     const_cast<char*>("GDALNoDataValue")}};
  TIFFMergeFieldInfo(tiff, info, 1);
  if(previous_extender) {
    previous_extender(tiff);
  }
}

/* ExtendTags, once, before the first image is opened */
static void RegisterTags() {
  static const bool registered = []() {
    previous_extender = TIFFSetTagExtender(ExtendTags);
    return true;
  }();
  (void)registered;
}

double shift::core::terrain::TiffImage::Range() const {
  return is_float ? 1.0 : std::ldexp(1.0, bits) - 1.0;
}

shift::core::terrain::TiffReader::~TiffReader() {
  if(tiff_) {
    TIFFClose(static_cast<TIFF*>(tiff_));
  }
}

bool shift::core::terrain::TiffReader::Open(const std::string& path,
                                            std::string& error) {
  if(tiff_) {
    TIFFClose(static_cast<TIFF*>(tiff_));
    tiff_ = nullptr;
  }
  TIFFSetWarningHandler(nullptr);
  RegisterTags();
  TIFF* tiff = TIFFOpen(path.c_str(), "r");
  if(!tiff) {
    error = "could not read the TIFF image";
    return false;
  }
  tiff_ = tiff;
  if(!ReadImage(error)) {
    TIFFClose(tiff);
    tiff_ = nullptr;
    return false;
  }
  return true;
}

bool shift::core::terrain::TiffReader::NextReducedImage(std::string& error) {
  error.clear();
  TIFF* tiff = static_cast<TIFF*>(tiff_);
  if(!tiff) {
    error = "no TIFF image open";
    return false;
  }
  while(!TIFFLastDirectory(tiff)) {
    if(!TIFFReadDirectory(tiff)) {
      error = "could not read image " + std::to_string(TIFFCurrentDirectory(tiff) + 1);
      return false;
    }
    uint32_t type = 0;
    TIFFGetFieldDefaulted(tiff, TIFFTAG_SUBFILETYPE, &type);
    if((type & FILETYPE_MASK) || !(type & FILETYPE_REDUCEDIMAGE)) {
      continue; // a mask, or another image of its own
    }
    return ReadImage(error);
  }
  return false;
}

bool shift::core::terrain::TiffReader::ReadImage(std::string& error) {
  TIFF* tiff = static_cast<TIFF*>(tiff_);
  uint32_t w = 0, h = 0;
  uint16_t bits = 0, channels = 1, format = SAMPLEFORMAT_UINT, planar = 1;
  TIFFGetField(tiff, TIFFTAG_IMAGEWIDTH, &w);
  TIFFGetField(tiff, TIFFTAG_IMAGELENGTH, &h);
  TIFFGetFieldDefaulted(tiff, TIFFTAG_BITSPERSAMPLE, &bits);
  TIFFGetFieldDefaulted(tiff, TIFFTAG_SAMPLESPERPIXEL, &channels);
  TIFFGetFieldDefaulted(tiff, TIFFTAG_SAMPLEFORMAT, &format);
  TIFFGetFieldDefaulted(tiff, TIFFTAG_PLANARCONFIG, &planar);
  is_float_ = format == SAMPLEFORMAT_IEEEFP;
  is_signed_ = format == SAMPLEFORMAT_INT;
  if(w < 2 || h < 2 ||
     (is_float_ && bits != 16 && bits != 32 && bits != 64) ||
     (!is_float_ && bits != 8 && bits != 16 && bits != 32)) {
    error = "the image must be a TIFF of at least 2 x 2 8, 16 or 32 bit "
            "integer or 16, 32 or 64 bit float samples";
    return false;
  }
  width_ = w;
  height_ = h;
  bits_ = bits;
  /* the first channel of each pixel */
  stride_ = planar == PLANARCONFIG_CONTIG ? channels : 1;
  channels_ = channels;
  tiled_ = TIFFIsTiled(tiff);
  /* GDAL's no data value, as text */
  has_nodata_ = false;
  /* as the tag is defined: by ExtendTags, or first by another library
  in the process, with its count passed */
  const char* nodata = nullptr;
  if(const TIFFField* field =
       TIFFFindField(tiff, TIFFTAG_GDAL_NODATA, TIFF_ANY)) {
    if(TIFFFieldDataType(field) == TIFF_ASCII) {
      if(TIFFFieldPassCount(field)) {
        void* data = nullptr;
        if(TIFFFieldReadCount(field) == TIFF_VARIABLE2) {
          uint32_t count = 0;
          if(TIFFGetField(tiff, TIFFTAG_GDAL_NODATA, &count, &data)) {
            nodata = static_cast<const char*>(data);
          }
        } else {
          uint16_t count = 0;
          if(TIFFGetField(tiff, TIFFTAG_GDAL_NODATA, &count, &data)) {
            nodata = static_cast<const char*>(data);
          }
        }
      } else {
        char* data = nullptr;
        if(TIFFGetField(tiff, TIFFTAG_GDAL_NODATA, &data)) {
          nodata = data;
        }
      }
    }
  }
  if(nodata) {
    char* end = nullptr;
    const double value = std::strtod(nodata, &end);
    if(end != nodata) {
      has_nodata_ = true;
      nodata_ = value;
    }
  }
  return true;
}

bool shift::core::terrain::TiffReader::ForEachBlock(
  const std::function<void(long, long, long, long,
                           const std::vector<double>&)>& block,
  std::string& error) {
  return Blocks(block, false, error);
}

bool shift::core::terrain::TiffReader::ForEachPixelBlock(
  const std::function<void(long, long, long, long,
                           const std::vector<double>&)>& block,
  std::string& error) {
  if(channels_ > 1 && stride_ != channels_) {
    error = "the channels of the image are not stored together";
    return false;
  }
  return Blocks(block, true, error);
}

bool shift::core::terrain::TiffReader::Blocks(
  const std::function<void(long, long, long, long,
                           const std::vector<double>&)>& block,
  bool all, std::string& error) {
  TIFF* tiff = static_cast<TIFF*>(tiff_);
  if(!tiff) {
    error = "no TIFF image open";
    return false;
  }
  const size_t sample_bytes = size_t(bits_ / 8);
  const size_t pixel_bytes = size_t(stride_) * sample_bytes;
  const size_t channels = all ? size_t(stride_) : 1;
  std::vector<double> samples;
  /* the samples of a block of w by h from buffer, rows pitch pixels apart */
  auto convert = [&](const std::vector<uint8_t>& buffer, long w, long h,
                     long pitch) {
    samples.resize(size_t(w) * size_t(h) * channels);
    for(long y = 0; y < h; y++) {
      for(long x = 0; x < w; x++) {
        const uint8_t* p =
          buffer.data() + (size_t(y) * size_t(pitch) + size_t(x)) * pixel_bytes;
        for(size_t c = 0; c < channels; c++) {
          double value =
            SampleValue(p + c * sample_bytes, bits_, is_float_, is_signed_);
          if(has_nodata_ && value == nodata_) {
            value = NAN;
          }
          samples[(size_t(y) * size_t(w) + size_t(x)) * channels + c] = value;
        }
      }
    }
  };
  if(tiled_) {
    uint32_t tile_w = 0, tile_h = 0;
    TIFFGetField(tiff, TIFFTAG_TILEWIDTH, &tile_w);
    TIFFGetField(tiff, TIFFTAG_TILELENGTH, &tile_h);
    if(tile_w == 0 || tile_h == 0) {
      error = "the tiled image has no tile size";
      return false;
    }
    std::vector<uint8_t> buffer(size_t(TIFFTileSize(tiff)));
    for(uint32_t row = 0; row < uint32_t(height_); row += tile_h) {
      for(uint32_t column = 0; column < uint32_t(width_); column += tile_w) {
        const uint32_t tile = TIFFComputeTile(tiff, column, row, 0, 0);
        if(TIFFGetStrileByteCount(tiff, tile) == 0) {
          continue; // left out of a sparse image
        }
        if(TIFFReadEncodedTile(tiff, tile, buffer.data(),
                               tmsize_t(buffer.size())) < 0) {
          error = "could not read the tile at column " +
                  std::to_string(column) + ", row " + std::to_string(row);
          return false;
        }
        const long w = std::min<long>(tile_w, width_ - column);
        const long h = std::min<long>(tile_h, height_ - row);
        convert(buffer, w, h, tile_w);
        block(column, row, w, h, samples);
      }
    }
    return true;
  }
  uint32_t rows_per_strip = 0;
  TIFFGetFieldDefaulted(tiff, TIFFTAG_ROWSPERSTRIP, &rows_per_strip);
  rows_per_strip = std::min<uint32_t>(std::max<uint32_t>(rows_per_strip, 1),
                                      uint32_t(height_));
  std::vector<uint8_t> buffer(size_t(TIFFStripSize(tiff)));
  for(uint32_t row = 0; row < uint32_t(height_); row += rows_per_strip) {
    const uint32_t strip = TIFFComputeStrip(tiff, row, 0);
    if(TIFFGetStrileByteCount(tiff, strip) == 0) {
      continue; // left out of a sparse image
    }
    if(TIFFReadEncodedStrip(tiff, strip, buffer.data(),
                            tmsize_t(buffer.size())) < 0) {
      error = "could not read row " + std::to_string(row);
      return false;
    }
    const long h = std::min<long>(rows_per_strip, height_ - row);
    convert(buffer, width_, h, width_);
    block(0, row, width_, h, samples);
  }
  return true;
}

bool ReadTiff(const std::string& path, TiffImage& image,
              std::string& error) {
  image = TiffImage();
  TiffReader reader;
  if(!reader.Open(path, error)) {
    return false;
  }
  const long w = reader.get_width();
  image.samples.assign(size_t(w) * size_t(reader.get_height()), NAN);
  const bool read = reader.ForEachBlock(
    [&](long column, long row, long width, long height,
        const std::vector<double>& samples) {
      for(long y = 0; y < height; y++) {
        std::memcpy(&image.samples[size_t(row + y) * size_t(w) + size_t(column)],
                    &samples[size_t(y) * size_t(width)],
                    size_t(width) * sizeof(double));
      }
    },
    error);
  if(!read) {
    image = TiffImage();
    return false;
  }
  image.width = w;
  image.height = reader.get_height();
  image.is_float = reader.is_float();
  image.bits = reader.get_bits();
  return true;
}

} // namespace terrain
} // namespace core
} // namespace shift
